#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <unistd.h>
#include <time.h>
#include <pthread.h>

#include "serial_pc.h"

#define SENSOR_N_ARRIVE  (1 << 0)
#define SENSOR_N_ENTER   (1 << 1)
#define SENSOR_S_ARRIVE  (1 << 2)
#define SENSOR_S_ENTER   (1 << 3)

#define LAMP_N_GREEN     (1 << 0)
#define LAMP_N_RED       (1 << 1)
#define LAMP_S_GREEN     (1 << 2)
#define LAMP_S_RED       (1 << 3)

#define DIR_NORTH 1
#define DIR_SOUTH 2

#define MAX_BRIDGE_CARS 64

typedef struct {
	int active;
	int dir;
	time_t exit_time;
} BridgeCar;

typedef struct {
	pthread_mutex_t lock;

	int serial_fd;
	int running;

	int northQueue;
	int southQueue;
	int bridgeCount;

	int northGreen;
	int northRed;
	int southGreen;
	int southRed;

	time_t lastNorthEnter;
	time_t lastSouthEnter;

	BridgeCar cars[MAX_BRIDGE_CARS];
} SimState;

//SUMARRY
//Takes input (n, s, e)
//Keeps track of queues and cars
//Talks to AVR
//Simulates cars entering and leaving after a set time

static void print_state(SimState *s) {
	printf("\rNQ:%d  SQ:%d  BR:%d  Lights:[NG:%d NR:%d SG:%d SR:%d]     \n",
	s->northQueue,
	s->southQueue,
	s->bridgeCount,
	s->northGreen,
	s->northRed,
	s->southGreen,
	s->southRed);
	fflush(stdout);
}

static void update_lamps_from_byte(SimState *s, uint8_t b) {
	s->northGreen = (b & LAMP_N_GREEN) ? 1 : 0;
	s->northRed   = (b & LAMP_N_RED)   ? 1 : 0;
	s->southGreen = (b & LAMP_S_GREEN) ? 1 : 0;
	s->southRed   = (b & LAMP_S_RED)   ? 1 : 0;
}

static int add_bridge_car(SimState *s, int dir, time_t now) {
	int i;
	for (i = 0; i < MAX_BRIDGE_CARS; i++) {
		if (!s->cars[i].active) {
			s->cars[i].active = 1;
			s->cars[i].dir = dir;
			s->cars[i].exit_time = now + 5;
			s->bridgeCount++;
			return 0;
		}
	}
	return -1;
}

static void remove_finished_cars(SimState *s, time_t now, int *changed) {
	int i;
	for (i = 0; i < MAX_BRIDGE_CARS; i++) {
		if (s->cars[i].active && s->cars[i].exit_time <= now) {
			s->cars[i].active = 0;
			if (s->bridgeCount > 0) {
				s->bridgeCount--;
			}
			*changed = 1;
		}
	}
}

//Thread 1: handles keyboard input
static void *input_thread(void *arg) {
	SimState *s = (SimState *)arg;

	while (1) {
		int ch = getchar();
		if (ch == EOF) {
			pthread_mutex_lock(&s->lock);
			s->running = 0;
			pthread_mutex_unlock(&s->lock);
			break;
		}

		if (ch == '\n' || ch == '\r') {
			continue;
		}

		if (ch == 'e') {
			pthread_mutex_lock(&s->lock);
			s->running = 0;
			pthread_mutex_unlock(&s->lock);
			break;
		}

		pthread_mutex_lock(&s->lock);

		if (ch == 'n') {
			s->northQueue++;
			serial_send_byte(s->serial_fd, SENSOR_N_ARRIVE);
			print_state(s);
			} else if (ch == 's') {
			s->southQueue++;
			serial_send_byte(s->serial_fd, SENSOR_S_ARRIVE);
			print_state(s);
		}

		pthread_mutex_unlock(&s->lock);
	}

	return NULL;
}

static void maybe_send_north_enter(SimState *s, time_t now, int *changed) {
	if (s->northGreen && s->northQueue > 0) {
		if (s->lastNorthEnter == 0 || now - s->lastNorthEnter >= 1) {
			if (add_bridge_car(s, DIR_NORTH, now) == 0) {
				s->northQueue--;
				s->lastNorthEnter = now;
				serial_send_byte(s->serial_fd, SENSOR_N_ENTER);
				*changed = 1;
			}
		}
	}
}

static void maybe_send_south_enter(SimState *s, time_t now, int *changed) {
	if (s->southGreen && s->southQueue > 0) {
		if (s->lastSouthEnter == 0 || now - s->lastSouthEnter >= 1) {
			if (add_bridge_car(s, DIR_SOUTH, now) == 0) {
				s->southQueue--;
				s->lastSouthEnter = now;
				serial_send_byte(s->serial_fd, SENSOR_S_ENTER);
				*changed = 1;
			}
		}
	}
}

static void *sim_thread(void *arg) {
	SimState *s = (SimState *)arg;

	while (1) {
		int changed = 0;
		uint8_t lamp_byte;
		int r;
		time_t now;

		pthread_mutex_lock(&s->lock);
		if (!s->running) {
			pthread_mutex_unlock(&s->lock);
			break;
		}
		pthread_mutex_unlock(&s->lock);

		r = serial_read_byte_timeout(s->serial_fd, &lamp_byte, 100);
		pthread_mutex_lock(&s->lock);

		if (r < 0) {
			s->running = 0;
			pthread_mutex_unlock(&s->lock);
			break;
		}

		if (r == 1) {
			update_lamps_from_byte(s, lamp_byte);
			changed = 1;
		}

		now = time(NULL);

		maybe_send_north_enter(s, now, &changed);
		maybe_send_south_enter(s, now, &changed);
		remove_finished_cars(s, now, &changed);

		if (changed) {
			print_state(s);
		}

		pthread_mutex_unlock(&s->lock);

		usleep(100000);
	}

	return NULL;
}

int main(int argc, char *argv[]) {
	SimState state;
	pthread_t input_tid;
	pthread_t sim_tid;
	int i;

	if (argc < 2) {
		fprintf(stderr, "Usage: %s /dev/ttyS0\n", argv[0]);
		return 1;
	}

	state.serial_fd = serial_open_port(argv[1]);
	if (state.serial_fd < 0) {
		return 1;
	}

	pthread_mutex_init(&state.lock, NULL);

	state.running = 1;
	state.northQueue = 0;
	state.southQueue = 0;
	state.bridgeCount = 0;
	state.northGreen = 0;
	state.northRed = 0;
	state.southGreen = 0;
	state.southRed = 0;
	state.lastNorthEnter = 0;
	state.lastSouthEnter = 0;

	for (i = 0; i < MAX_BRIDGE_CARS; i++) {
		state.cars[i].active = 0;
		state.cars[i].dir = 0;
		state.cars[i].exit_time = 0;
	}

	printf("Bridge simulator started.\n");
	printf("Commands:\n");
	printf("  n = enqueue northbound car\n");
	printf("  s = enqueue southbound car\n");
	printf("  e = exit\n\n");
	print_state(&state);

	pthread_create(&input_tid, NULL, input_thread, &state);
	pthread_create(&sim_tid, NULL, sim_thread, &state);

	pthread_join(input_tid, NULL);

	pthread_mutex_lock(&state.lock);
	state.running = 0;
	pthread_mutex_unlock(&state.lock);

	pthread_join(sim_tid, NULL);

	serial_close_port(state.serial_fd);
	pthread_mutex_destroy(&state.lock);

	printf("\nSimulator exited.\n");
	return 0;
}