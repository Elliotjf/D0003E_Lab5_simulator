#include "serial_pc.h"

#include <stdio.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <errno.h>
#include <string.h>
#include <sys/select.h>


int serial_open_port(const char *port_name) {
	int fd = open(port_name, O_RDWR | O_NOCTTY);
	if (fd < 0) {
		perror("open serial port");
		return -1;
	}

	{
		struct termios tty;

		if (tcgetattr(fd, &tty) != 0) {
			perror("tcgetattr");
			close(fd);
			return -1;
		}

		cfsetispeed(&tty, B9600);
		cfsetospeed(&tty, B9600);

		tty.c_cflag &= ~PARENB;
		tty.c_cflag &= ~CSTOPB;
		tty.c_cflag &= ~CSIZE;
		tty.c_cflag |= CS8;
		tty.c_cflag |= CREAD | CLOCAL;

		#ifdef CRTSCTS
		tty.c_cflag &= ~CRTSCTS;
		#endif

		tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
		tty.c_iflag &= ~(IXON | IXOFF | IXANY);
		tty.c_iflag &= ~(INLCR | ICRNL | IGNCR);
		tty.c_oflag &= ~OPOST;

		tty.c_cc[VMIN] = 0;
		tty.c_cc[VTIME] = 0;

		if (tcsetattr(fd, TCSANOW, &tty) != 0) {
			perror("tcsetattr");
			close(fd);
			return -1;
		}
	}

	return fd;
}

void serial_close_port(int fd) {
	if (fd >= 0) {
		close(fd);
	}
}

//Used when car arrives or enters bridge
int serial_send_byte(int fd, uint8_t data) {
	ssize_t written = write(fd, &data, 1);
	if (written != 1) {
		perror("write");
		return -1;
	}
	return 0;
}

//Used for new lamp states
int serial_read_byte(int fd, uint8_t *data) {
	ssize_t n = read(fd, data, 1);
	if (n != 1) {
		perror("read");
		return -1;
	}
	return 0;
}

int serial_read_byte_timeout(int fd, uint8_t *data, int timeout_ms) {
	fd_set readfds;
	struct timeval tv;
	int ret;

	FD_ZERO(&readfds);
	FD_SET(fd, &readfds);

	tv.tv_sec = timeout_ms / 1000;
	tv.tv_usec = (timeout_ms % 1000) * 1000;

	ret = select(fd + 1, &readfds, NULL, NULL, &tv);
	if (ret < 0) {
		perror("select");
		return -1;
	}

	if (ret == 0) {
		return 0;   /* timeout */
	}

	if (FD_ISSET(fd, &readfds)) {
		ssize_t n = read(fd, data, 1);
		if (n == 1) {
			return 1;
		}
		if (n < 0) {
			perror("read");
			return -1;
		}
	}

	return 0;
}