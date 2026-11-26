/*
 * roboclaw library implementation
 *
 * Copyright 2018 (C) Bartosz Meglicki <meglickib@gmail.com>
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/.
 *
 */

#include "roboclaw.h"

#include <stdint.h> //uint8_t, int16_t, int32_t
#include "roboclaw_estop.h"
#include <unistd.h>		//read, close
#include <fcntl.h>		//O_RDWR file open flag
#include <termios.h>	//struct termios, tcgetattr, tcsetattr, cfsetispeed, tcflush
#include <assert.h>		//assert
#include <endian.h>		//htobe16, htobe32, be16toh
#include <string.h>		//memcpy
#include <sys/select.h> //select
#include <malloc.h>		//malloc, free
#include <errno.h>		//errno

// default library values
enum
{
	ROBOCLAW_DEFAULT_RETRIES = 3,
	ROBOCLAW_DEFAULT_STRICT_0XFF_ACK = 0,
	ROBOCLAW_B2400_TIMEOUT_MS = 100,
	ROBOCLAW_B9600_TIMEOUT_MS = 30,
	ROBOCLAW_B19200_TIMEOUT_MS = 20,
	ROBOCLAW_B38400_TIMEOUT_MS = 15,
	ROBOCLAW_B57600_TIMEOUT_MS = 13,
	ROBOCLAW_B115200_ABOVE_TIMEOUT_MS = 12,
	ROBOCLAW_B460800_TIMEOUT_MS = 5
};

// ACK bytes, crc sizes, reply sizes
enum
{
	ROBOCLAW_ACK_BYTE = 0xff,
	ROBOCLAW_ACK_BYTES = 1,
	ROBOCLAW_CRC16_BYTES = 2,
	ROBOCLAW_READ_MAIN_BATTERY_REPLY_BYTES = 4,
	ROBOCLAW_READ_ENCODERS_REPLY_BYTES = 12
};

enum
{
	ROBOCLAW_BUFFER_SIZE = 128
}; // has to be big enough to accomodate both command and its reply

struct roboclaw
{
	int fd;
	int timeout_ms;
	int retries;
	int strict_0xFF_ACK;
	struct termios initial_termios;
	struct termios actual_termios;
	uint8_t main_volt_extra; /* 5th byte of GETMINMAXMAINVOLTAGES on v4.2.8, echoed in SETMAINVOLTAGES */
	uint8_t buffer[ROBOCLAW_BUFFER_SIZE];
};

// Roboclaw commands
enum
{
	M1FORWARD = 0,
	M1BACKWARD = 1,
	SETMINMB = 2,
	SETMAXMB = 3,
	M2FORWARD = 4,
	M2BACKWARD = 5,
	M17BIT = 6,
	M27BIT = 7,
	MIXEDFORWARD = 8,
	MIXEDBACKWARD = 9,
	MIXEDRIGHT = 10,
	MIXEDLEFT = 11,
	MIXEDFB = 12,
	MIXEDLR = 13,
	GETM1ENC = 16,
	GETM2ENC = 17,
	GETM1SPEED = 18,
	GETM2SPEED = 19,
	RESETENC = 20,
	GETVERSION = 21,
	SETM1ENCCOUNT = 22,
	SETM2ENCCOUNT = 23,
	GETMBATT = 24,
	GETLBATT = 25,
	SETMINLB = 26,
	SETMAXLB = 27,
	SETM1PID = 28,
	SETM2PID = 29,
	GETM1ISPEED = 30,
	GETM2ISPEED = 31,
	M1DUTY = 32,
	M2DUTY = 33,
	MIXEDDUTY = 34,
	M1SPEED = 35,
	M2SPEED = 36,
	MIXEDSPEED = 37,
	M1SPEEDACCEL = 38,
	M2SPEEDACCEL = 39,
	MIXEDSPEEDACCEL = 40,
	M1SPEEDDIST = 41,
	M2SPEEDDIST = 42,
	MIXEDSPEEDDIST = 43,
	M1SPEEDACCELDIST = 44,
	M2SPEEDACCELDIST = 45,
	MIXEDSPEEDACCELDIST = 46,
	GETBUFFERS = 47,
	GETPWMS = 48,
	GETCURRENTS = 49,
	MIXEDSPEED2ACCEL = 50,
	MIXEDSPEED2ACCELDIST = 51,
	M1DUTYACCEL = 52,
	M2DUTYACCEL = 53,
	MIXEDDUTYACCEL = 54,
	READM1PID = 55,
	READM2PID = 56,
	SETMAINVOLTAGES = 57,
	SETLOGICVOLTAGES = 58,
	GETMINMAXMAINVOLTAGES = 59,
	GETMINMAXLOGICVOLTAGES = 60,
	SETM1POSPID = 61,
	SETM2POSPID = 62,
	READM1POSPID = 63,
	READM2POSPID = 64,
	M1SPEEDACCELDECCELPOS = 65,
	M2SPEEDACCELDECCELPOS = 66,
	MIXEDSPEEDACCELDECCELPOS = 67,
	SETM1DEFAULTACCEL = 68,
	SETM2DEFAULTACCEL = 69,
	SETPINFUNCTIONS = 74,
	GETPINFUNCTIONS = 75,
	SETDEADBAND = 76,
	GETDEADBAND = 77,
	GETENCODERS = 78,
	GETISPEEDS = 79,
	RESTOREDEFAULTS = 80,
	GETTEMP = 82,
	GETTEMP2 = 83, // Only valid on some models
	GETERROR = 90,
	GETENCODERMODE = 91,
	SETM1ENCODERMODE = 92,
	SETM2ENCODERMODE = 93,
	WRITENVM = 94,
	READNVM = 95, // Reloads values from Flash into Ram
	SETCONFIG = 98,
	GETCONFIG = 99,
	SETM1MAXCURRENT = 133,
	SETM2MAXCURRENT = 134,
	GETM1MAXCURRENT = 135,
	GETM2MAXCURRENT = 136,
	SETPWMMODE = 148,
	GETPWMMODE = 149,
	FLAGBOOTLOADER = 255
}; // Only available via USB communications

/* Protocol related declarations */

// crc16 related functions
static uint16_t update_crc16(uint8_t *packet, const int bytes, uint16_t crc);
static uint16_t calculate_crc16(uint8_t *packet, const int bytes);
static uint16_t decode_crc16(uint8_t *buffer);

// ACKed commands
static int encode_duty_m1m2(uint8_t *buffer, uint8_t address, int16_t duty1, int16_t duty2);
static int encode_speed_m1m2(uint8_t *buffer, uint8_t address, int32_t speed1, int32_t speed2);
static int encode_speed_accel_m1m2(uint8_t *buffer, uint8_t address, int32_t speed1, int32_t speed2, uint32_t accel);

// Commands with reply
static int encode_read_main_battery_voltage(uint8_t *buffer, uint8_t address, uint16_t *cmd_crc16);
static int encode_read_enc_m1(uint8_t *buffer, uint8_t address, uint16_t *cmd_crc16);
static int encode_read_enc_m2(uint8_t *buffer, uint8_t address, uint16_t *cmd_crc16);

static int16_t decode_read_main_battery_voltage(uint8_t *buffer);
static int32_t decode_single_encoder(uint8_t *buffer);

/* tty communication helper functions */
static int write_all(int fd, uint8_t *data, int data_size);
static int wait_input(int fd, struct termios *io, int bytes_read, int timeout_ms);
static int send_cmd_wait_answer(struct roboclaw *rc, int bytes_write, int bytes_read, uint16_t cmd_crc16);
static int flush_io(int fd);

/* Protocol related implementation */

/* encode and decode primitives functions */
static int encode_uint16(uint8_t *buffer, int bytes, uint16_t value)
{
	value = htobe16(value);
	memcpy(buffer + bytes, &value, sizeof(value));
	return sizeof(value);
}
static uint16_t decode_uint16(uint8_t *buffer)
{
	uint16_t value;
	memcpy(&value, buffer, sizeof(value));
	return be16toh(value);
}
static int encode_uint32(uint8_t *buffer, int bytes, uint32_t value)
{
	value = htobe32(value);
	memcpy(buffer + bytes, &value, sizeof(value));
	return sizeof(value);
}
static int encode_int32(uint8_t *buffer, int bytes, int32_t value)
{
	uint32_t uval;
	memcpy(&uval, &value, sizeof(uval));
	uval = htobe32(uval);
	memcpy(buffer + bytes, &uval, sizeof(uval));
	return sizeof(uval);
}
static uint32_t decode_uint32_t(uint8_t *buffer)
{
	uint32_t value;
	memcpy(&value, buffer, sizeof(value));
	return be32toh(value);
}

/* crc16 functions */
static uint16_t update_crc16(uint8_t *packet, const int bytes, uint16_t crc)
{
	int byte;
	uint8_t bit;

	for (byte = 0; byte < bytes; byte++)
	{
		crc = crc ^ ((unsigned int)packet[byte] << 8);
		for (bit = 0; bit < 8; ++bit)
			if (crc & 0x8000)
				crc = (crc << 1) ^ 0x1021;
			else
				crc = crc << 1;
	}
	return crc;
}

static uint16_t calculate_crc16(uint8_t *packet, const int bytes)
{
	return update_crc16(packet, bytes, 0);
}

static uint16_t decode_crc16(uint8_t *buffer)
{
	return decode_uint16(buffer);
}

static int encode_checksum(uint8_t *buffer, int bytes)
{
	uint16_t checksum = calculate_crc16(buffer, bytes);
	return encode_uint16(buffer, bytes, checksum);
}

/* encode commands functions */

static int encode_duty_m1m2(uint8_t *buffer, uint8_t address, int16_t duty1, int16_t duty2)
{
	uint8_t bytes = 0;
	buffer[bytes++] = address;
	buffer[bytes++] = MIXEDDUTY;
	bytes += encode_uint16(buffer, bytes, duty1);
	bytes += encode_uint16(buffer, bytes, duty2);
	bytes += encode_checksum(buffer, bytes);

	return bytes;
}

static int encode_speed_m1m2(uint8_t *buffer, uint8_t address, int32_t speed1, int32_t speed2)
{
	uint8_t bytes = 0;
	buffer[bytes++] = address;
	buffer[bytes++] = MIXEDSPEED;
	bytes += encode_int32(buffer, bytes, speed1);
	bytes += encode_int32(buffer, bytes, speed2);
	bytes += encode_checksum(buffer, bytes);

	return bytes;
}

static int encode_speed_accel_m1m2(uint8_t *buffer, uint8_t address, int32_t speed1, int32_t speed2, uint32_t accel)
{
	uint8_t bytes = 0;
	buffer[bytes++] = address;
	buffer[bytes++] = MIXEDSPEEDACCEL;
	bytes += encode_uint32(buffer, bytes, accel);
	bytes += encode_int32(buffer, bytes, speed1);
	bytes += encode_int32(buffer, bytes, speed2);
	bytes += encode_checksum(buffer, bytes);

	return bytes;
}

// encode read commands functions
//
// roboclaw doesn't expect checksum sent on commands with replies
// however it calculates checksum on both command it received and and reply it sends (combined)
static int encode_read_main_battery_voltage(uint8_t *buffer, uint8_t address, uint16_t *cmd_crc16)
{
	uint8_t bytes = 0;
	buffer[bytes++] = address;
	buffer[bytes++] = GETMBATT;

	*cmd_crc16 = calculate_crc16(buffer, bytes);

	return bytes;
}

// Individual encoder read: reply is [4 value][1 status][2 CRC] = 7 bytes
static int encode_read_enc_m1(uint8_t *buffer, uint8_t address, uint16_t *cmd_crc16)
{
	uint8_t bytes = 0;
	buffer[bytes++] = address;
	buffer[bytes++] = GETM1ENC;
	*cmd_crc16 = calculate_crc16(buffer, bytes);
	return bytes;
}

static int encode_read_enc_m2(uint8_t *buffer, uint8_t address, uint16_t *cmd_crc16)
{
	uint8_t bytes = 0;
	buffer[bytes++] = address;
	buffer[bytes++] = GETM2ENC;
	*cmd_crc16 = calculate_crc16(buffer, bytes);
	return bytes;
}

static int32_t decode_single_encoder(uint8_t *buffer)
{
	return (int32_t)decode_uint32_t(buffer);
	// byte 4 is status, bytes 5-6 are CRC — handled by send_cmd_wait_answer
}

static int16_t decode_read_main_battery_voltage(uint8_t *buffer)
{
	return decode_uint16(buffer);
}

/* tty communication helper functions */

static int write_all(int fd, uint8_t *data, int data_size)
{
	int result;
	int written = 0;

	while (written < data_size)
	{
		if ((result = write(fd, data + written, data_size - written)) == -1)
			return -1;
		written += result;
	}
	return 0;
}

// -1 on error (can be signal like EINTR), 0 on timetout, 1 on  input
// Tell through termios that we want to be woken up only if bytes_read bytes are waiting
// Timewout if ROBOCLAW_PACKET_TIMEOUT_MS is exceeded
static int wait_input(int fd, struct termios *io, int bytes_read, int timeout_ms)
{
	struct timeval tv;
	fd_set rfds;
	int ret;

	FD_ZERO(&rfds);
	FD_SET(fd, &rfds);

	tv.tv_sec = 0;
	tv.tv_usec = timeout_ms * 1000;

	// tell the system to only wake us up if enough data is waiting
	//
	if (io->c_cc[VMIN] != bytes_read)
	{
		io->c_cc[VMIN] = bytes_read;
		if (tcsetattr(fd, TCSANOW, io) < 0)
			return -1; // different error?
	}

	if ((ret = select(fd + 1, &rfds, NULL, NULL, &tv)) < 0)
		return ret; // EINTR or some other error, errno set

	if (ret == 0)
		return 0;

	return 1;
}

// ROBOCLAW_ERROR (-1) on IO error (errno set), ROBOCLAW_RETRIES_EXCEEDED(-2) on exceeded retries, ROBOCLAW_OK (0) on success
// send the `bytes_write` long command and wait until timeout for `bytes read` bytes reply
// Retry at most `rc->retries` times both if timeout on send or received incorrect checksum
// If expected `bytes read` is single byte, expect the 0xFF ACK byte, otherwise expect reply followed by CRC
static int send_cmd_wait_answer(struct roboclaw *rc, int bytes_write, int bytes_read, uint16_t cmd_crc16)
{
	int r, status;

	uint16_t calculated_crc16, received_crc16;

	// block with send/receive/crc check retries (this means roboclaw received correctly but crc failure happened on response)
	for (r = 0; r < rc->retries; ++r)
	{
		// block with send/wait for answer retries on timeout (this means that roboclaw didn't receive correctly)
		for (; r < rc->retries; ++r)
		{
			if (write_all(rc->fd, rc->buffer, bytes_write) == -1)
				return ROBOCLAW_ERROR; // error, errno set

			if ((status = wait_input(rc->fd, &rc->actual_termios, bytes_read, rc->timeout_ms)) == 1)
				break; // got answer

			if (status == -1)
				return ROBOCLAW_ERROR; // error, errno set

			// otherwise ret == 0, timetout, retry if requested
			// fprintf(stderr, "command timeout, retrying %d\n", r);
			if (flush_io(rc->fd) == -1)
				return ROBOCLAW_ERROR;
		}

		if (r >= rc->retries)
			return ROBOCLAW_RETRIES_EXCEEDED;

		// input is waiting
		if ((status = read(rc->fd, rc->buffer + bytes_write, bytes_read)) == -1)
			return ROBOCLAW_ERROR; // errno set

		// if no error we may expect to be woken when enough bytes are waiting, this is what we told the OS through VMIN
		assert(status == bytes_read);

		// special case, command with ACK reply only has no crc only ACK byte
		if (bytes_read == ROBOCLAW_ACK_BYTES)
		{
			if (!rc->strict_0xFF_ACK || rc->buffer[bytes_write] == ROBOCLAW_ACK_BYTE)
				return ROBOCLAW_OK;
			if (flush_io(rc->fd) == -1)
				return ROBOCLAW_ERROR;
			continue;
		}

		// now calculate and check crc16
		calculated_crc16 = update_crc16(rc->buffer + bytes_write, bytes_read - ROBOCLAW_CRC16_BYTES, cmd_crc16);
		received_crc16 = decode_crc16(rc->buffer + bytes_write + bytes_read - ROBOCLAW_CRC16_BYTES);

		if (calculated_crc16 == received_crc16)
			return ROBOCLAW_OK;

		// if we got this far we received answer with CRC faiulure
		if (flush_io(rc->fd) == -1)
			return ROBOCLAW_ERROR;
	}

	return ROBOCLAW_RETRIES_EXCEEDED;
}

static int flush_io(int fd)
{
	return tcflush(fd, TCIOFLUSH);
}

/* Init and teardown functions */

struct roboclaw *roboclaw_init(const char *tty, int baudrate)
{
	int timeout_ms;
	if (baudrate == 2400)
		timeout_ms = ROBOCLAW_B2400_TIMEOUT_MS;
	else if (baudrate == 9600)
		timeout_ms = ROBOCLAW_B9600_TIMEOUT_MS;
	else if (baudrate == 19200)
		timeout_ms = ROBOCLAW_B19200_TIMEOUT_MS;
	else if (baudrate == 38400)
		timeout_ms = ROBOCLAW_B38400_TIMEOUT_MS;
	else if (baudrate == 57600)
		timeout_ms = ROBOCLAW_B57600_TIMEOUT_MS;
	else if (baudrate == 460800)
		timeout_ms = ROBOCLAW_B460800_TIMEOUT_MS;
	else
		timeout_ms = ROBOCLAW_B115200_ABOVE_TIMEOUT_MS;

	return roboclaw_init_ext(tty, baudrate, timeout_ms, ROBOCLAW_DEFAULT_RETRIES, ROBOCLAW_DEFAULT_STRICT_0XFF_ACK);
}

struct roboclaw *roboclaw_init_ext(const char *tty, int baudrate, int timeout_ms, int retries, int strict_0xFF_ACK)
{
	struct roboclaw *rc;
	speed_t speed = 0;

	if (baudrate == 2400)
		speed = B2400;
	else if (baudrate == 9600)
		speed = B9600;
	else if (baudrate == 19200)
		speed = B19200;
	else if (baudrate == 38400)
		speed = B38400;
	else if (baudrate == 57600)
		speed = B57600;
	else if (baudrate == 115200)
		speed = B115200;
	else if (baudrate == 230400)
		speed = B230400;

// B460800 is non-standard but is defined on modern systems
#ifdef B460800
	if (baudrate == 460800)
		speed = B460800;
#endif

	if (speed == 0)
	{
		errno = EINVAL;
		return NULL;
	}

	rc = (struct roboclaw *)malloc(sizeof(struct roboclaw));

	if (rc == NULL)
		return NULL;

	rc->timeout_ms = timeout_ms;
	rc->retries = retries;
	rc->main_volt_extra = 0x14; /* value seen on the 2x7A v4.2.8; replaced by the first read */
	rc->strict_0xFF_ACK = strict_0xFF_ACK;

	if ((rc->fd = open(tty, O_RDWR)) == -1)
	{
		free(rc);
		return NULL;
	}

	if (tcgetattr(rc->fd, &rc->initial_termios) < 0)
	{
		close(rc->fd);
		free(rc);
		return NULL;
	}

	rc->actual_termios.c_iflag = rc->actual_termios.c_oflag = rc->actual_termios.c_lflag = 0;
	rc->actual_termios.c_cflag = CS8 | CREAD | CLOCAL; // 8 bit characters
	rc->actual_termios.c_cc[VMIN] = 1;
	rc->actual_termios.c_cc[VTIME] = 0;

	if (cfsetispeed(&rc->actual_termios, speed) < 0 || cfsetospeed(&rc->actual_termios, speed) < 0)
	{
		close(rc->fd);
		free(rc);
		return NULL;
	}

	if (tcsetattr(rc->fd, TCSAFLUSH, &rc->actual_termios) < 0)
	{
		close(rc->fd);
		free(rc);
		return NULL;
	}

	// from man (TO DO)
	// Note that tcsetattr() returns success if any of the  requested  changes
	// could  be  successfully  carried  out.  Therefore, when making multiple
	// changes it may be necessary to follow this call with a further call  to
	// tcgetattr() to check that all changes have been performed successfully.
	//
	// this is still edge case to consider, some settings may have not been made
	// solution tcgetattr and check settings we made for equality

	roboclaw_estop_init(); /* export GPIO57, drive high — deassert e-stop */
	return rc;
}

int roboclaw_close(struct roboclaw *rc)
{
	int error = 0;

	if (rc == NULL)
		return ROBOCLAW_OK;

	roboclaw_estop_assert(); /* drive GPIO57 low — safe before closing serial */

	// Note that tcsetattr() returns success if any of the  requested  changes
	// could  be  successfully  carried  out.  Therefore, when making multiple
	// changes it may be necessary to follow this call with a further call  to
	// tcgetattr() to check that all changes have been performed successfully.
	error |= tcsetattr(rc->fd, TCSANOW, &rc->initial_termios) < 0;
	error |= close(rc->fd) < 0;

	free(rc);

	if (error)
		return ROBOCLAW_ERROR;

	return ROBOCLAW_OK;
}

/* User communication functions */
/* ACKed commands, on success roboclaw replies with single byt 0xFF acknowledge  */
/* User encodes the command, calculates the crc and sends command with crc checksum */

int roboclaw_duty_m1m2(struct roboclaw *rc, uint8_t address, int16_t duty_m1, int16_t duty_m2)
{
	int bytes = encode_duty_m1m2(rc->buffer, address, duty_m1, duty_m2);
	return send_cmd_wait_answer(rc, bytes, ROBOCLAW_ACK_BYTES, 0);
}

/* Encode SETM1PID (28) or SETM2PID (29).
 * Wire format: [addr][cmd][D:4][P:4][I:4][QPPS:4][CRC:2]
 * Gains are stored as fixed-point uint32 (float * 65536). */
static int encode_set_velocity_pid(uint8_t *buffer, uint8_t address, uint8_t cmd,
								   const roboclaw_vel_pid_t *pid, uint32_t qpps)
{
	uint8_t bytes = 0;
	buffer[bytes++] = address;
	buffer[bytes++] = cmd;
	bytes += encode_uint32(buffer, bytes, (uint32_t)(pid->kd * 65536.0f));
	bytes += encode_uint32(buffer, bytes, (uint32_t)(pid->kp * 65536.0f));
	bytes += encode_uint32(buffer, bytes, (uint32_t)(pid->ki * 65536.0f));
	bytes += encode_uint32(buffer, bytes, qpps);
	bytes += encode_checksum(buffer, bytes);
	return bytes;
}

int roboclaw_set_velocity_pid(struct roboclaw *rc, uint8_t address,
							  const roboclaw_vel_pid_t *pid, uint32_t qpps)
{
	int ret, bytes;
	bytes = encode_set_velocity_pid(rc->buffer, address, SETM1PID, pid, qpps);
	if ((ret = send_cmd_wait_answer(rc, bytes, ROBOCLAW_ACK_BYTES, 0)) != ROBOCLAW_OK)
		return ret;
	bytes = encode_set_velocity_pid(rc->buffer, address, SETM2PID, pid, qpps);
	return send_cmd_wait_answer(rc, bytes, ROBOCLAW_ACK_BYTES, 0);
}

int roboclaw_reset_encoders(struct roboclaw *rc, uint8_t address)
{
	uint8_t bytes = 0;
	rc->buffer[bytes++] = address;
	rc->buffer[bytes++] = RESETENC;
	bytes += encode_checksum(rc->buffer, bytes);
	return send_cmd_wait_answer(rc, bytes, ROBOCLAW_ACK_BYTES, 0);
}

int roboclaw_speed_m1m2(struct roboclaw *rc, uint8_t address, int speed_m1, int speed_m2)
{
	int bytes = encode_speed_m1m2(rc->buffer, address, speed_m1, speed_m2);
	return send_cmd_wait_answer(rc, bytes, ROBOCLAW_ACK_BYTES, 0);
}

int roboclaw_speed_accel_m1m2(struct roboclaw *rc, uint8_t address, int speed_m1, int speed_m2, int accel)
{
	int bytes = encode_speed_accel_m1m2(rc->buffer, address, speed_m1, speed_m2, accel);
	return send_cmd_wait_answer(rc, bytes, ROBOCLAW_ACK_BYTES, 0);
}

/* User communication functions
 * Commands with replies, on success roboclaw replies with answer followed by CRC checksum
 * User calculates CRC on command he sends, doesn't send the crc
 * Roboclaw calulates CRC starting with user command and continues on its reply, sends the CRC
 * Finally user retrieves answer with CRC and calculates CRC both on what was sent and received
 * compares calculated to received
 */

int roboclaw_main_battery_voltage(struct roboclaw *rc, uint8_t address, int16_t *voltage)
{
	int bytes, ret;
	uint16_t sent_crc16;

	bytes = encode_read_main_battery_voltage(rc->buffer, address, &sent_crc16);

	if ((ret = send_cmd_wait_answer(rc, bytes, ROBOCLAW_READ_MAIN_BATTERY_REPLY_BYTES, sent_crc16)) < 0)
		return ret; // IO error or retries exceeded

	*voltage = decode_read_main_battery_voltage(rc->buffer + bytes);

	return ROBOCLAW_OK;
}

int roboclaw_encoders(struct roboclaw *rc, uint8_t address, int32_t *enc_m1, int32_t *enc_m2)
{
	int bytes, ret;
	uint16_t sent_crc16;

	// Read M1
	bytes = encode_read_enc_m1(rc->buffer, address, &sent_crc16);
	if ((ret = send_cmd_wait_answer(rc, bytes, 7, sent_crc16)) < 0)
		return ret;
	*enc_m1 = decode_single_encoder(rc->buffer + bytes);

	// Read M2
	bytes = encode_read_enc_m2(rc->buffer, address, &sent_crc16);
	if ((ret = send_cmd_wait_answer(rc, bytes, 7, sent_crc16)) < 0)
		return ret;
	*enc_m2 = decode_single_encoder(rc->buffer + bytes);

	return ROBOCLAW_OK;
}

/* ── Encoder speed (GETM1SPEED cmd 18, GETM2SPEED cmd 19) ──────────────────
 * Reply: [speed:4][direction:1][CRC:2] = 7 bytes
 * direction 0 = forward (+), 1 = backward (−)
 */
static int encode_read_speed(uint8_t *buffer, uint8_t address, uint8_t cmd, uint16_t *crc)
{
	uint8_t bytes = 0;
	buffer[bytes++] = address;
	buffer[bytes++] = cmd;
	*crc = calculate_crc16(buffer, bytes);
	return bytes;
}

int roboclaw_encoder_speeds(struct roboclaw *rc, uint8_t address,
							int32_t *m1_qpps, int32_t *m2_qpps)
{
	int bytes, ret;
	uint16_t crc;

	bytes = encode_read_speed(rc->buffer, address, GETM1SPEED, &crc);
	if ((ret = send_cmd_wait_answer(rc, bytes, 7, crc)) < 0)
		return ret;
	{
		uint32_t raw = decode_uint32_t(rc->buffer + bytes);
		uint8_t dir = rc->buffer[bytes + 4];
		int32_t v = (int32_t)raw; /* firmware sends two's complement */
		if (dir && v > 0)
			v = -v; /* apply dir byte only if raw was unsigned */
		*m1_qpps = v;
	}

	bytes = encode_read_speed(rc->buffer, address, GETM2SPEED, &crc);
	if ((ret = send_cmd_wait_answer(rc, bytes, 7, crc)) < 0)
		return ret;
	{
		uint32_t raw = decode_uint32_t(rc->buffer + bytes);
		uint8_t dir = rc->buffer[bytes + 4];
		int32_t v = (int32_t)raw; /* firmware sends two's complement */
		if (dir && v > 0)
			v = -v; /* apply dir byte only if raw was unsigned */
		*m2_qpps = v;
	}

	return ROBOCLAW_OK;
}

/* ── Temperature (GETTEMP cmd 82) ──────────────────────────────────────────
 * Reply: [temp:2][CRC:2] = 4 bytes; temp value is °C × 10
 */
int roboclaw_temperature(struct roboclaw *rc, uint8_t address, float *temp_c)
{
	uint8_t bytes = 0;
	uint16_t crc;
	rc->buffer[bytes++] = address;
	rc->buffer[bytes++] = GETTEMP;
	crc = calculate_crc16(rc->buffer, bytes);
	int ret = send_cmd_wait_answer(rc, bytes, 4, crc);
	if (ret != ROBOCLAW_OK)
		return ret;
	uint16_t raw = decode_uint16(rc->buffer + bytes);
	*temp_c = raw / 10.0f;
	return ROBOCLAW_OK;
}

/* ── Motor current ──────────────────────────────────────────────────
 * GETCURRENTS (49) returns two signed 16-bit values in 10 mA units, so the
 * full scale is ±327.67 A and the resolution is 0.01 A.
 *
 * SIGNED IS THE POINT. A motor that is braking or being back-driven pushes
 * current back into the pack and reads negative. Decoding these as unsigned
 * turns a -2 A regen into 653 A of nonsense, which is how you end up chasing
 * a measurement bug instead of a robot.
 *
 * Reply is 4 data bytes + 2 CRC = 6. */
int roboclaw_currents(struct roboclaw *rc, uint8_t address, float *m1_amps, float *m2_amps)
{
	uint8_t bytes = 0;
	uint16_t crc;
	rc->buffer[bytes++] = address;
	rc->buffer[bytes++] = GETCURRENTS;
	crc = calculate_crc16(rc->buffer, bytes);
	int ret = send_cmd_wait_answer(rc, bytes, 6, crc);
	if (ret != ROBOCLAW_OK)
		return ret;
	int16_t raw1 = (int16_t)decode_uint16(rc->buffer + bytes);
	int16_t raw2 = (int16_t)decode_uint16(rc->buffer + bytes + 2);
	*m1_amps = raw1 / 100.0f;
	*m2_amps = raw2 / 100.0f;
	return ROBOCLAW_OK;
}

/* SETM1MAXCURRENT (133) / SETM2MAXCURRENT (134):
 *     address, cmd, max(4 bytes, 10 mA units), min(4 bytes, must be 0), CRC(2)
 * The controller limits in hardware, far faster than anything this firmware
 * could do over a 1 ms serial round trip. This is the protection that matters;
 * the fuse is backup for a dead short, not an operating limit. */
static int encode_set_max_current(uint8_t *buffer, uint8_t address, uint8_t cmd, uint32_t max_10ma)
{
	uint8_t bytes = 0;
	buffer[bytes++] = address;
	buffer[bytes++] = cmd;
	bytes += encode_uint32(buffer, bytes, max_10ma);
	bytes += encode_uint32(buffer, bytes, 0u);
	bytes += encode_checksum(buffer, bytes);

	return bytes;
}

int roboclaw_set_max_current(struct roboclaw *rc, uint8_t address, int motor, float amps)
{
	if (amps < 0.0f)
		amps = 0.0f;
	if (amps > 300.0f)
		amps = 300.0f;
	uint32_t raw = (uint32_t)(amps * 100.0f + 0.5f);
	uint8_t cmd = (motor == 0) ? SETM1MAXCURRENT : SETM2MAXCURRENT;
	int bytes = encode_set_max_current(rc->buffer, address, cmd, raw);
	return send_cmd_wait_answer(rc, bytes, ROBOCLAW_ACK_BYTES, 0);
}

/* SETMAINVOLTAGES (57): [min:2][max:2], 0.1 V units. Below min the claw
 * flags Main Batt Low; max is the over-voltage (regen) limit. RAM only on
 * v4.2.8 -- WriteNVM resets it -- so balance_bot re-applies it every start. */
int roboclaw_set_main_battery_limits(struct roboclaw *rc, uint8_t address, float vmin, float vmax)
{
	uint8_t bytes = 0;
	rc->buffer[bytes++] = address;
	rc->buffer[bytes++] = SETMAINVOLTAGES;
	bytes += encode_uint16(rc->buffer, bytes, (uint16_t)(vmin * 10.0f + 0.5f));
	bytes += encode_uint16(rc->buffer, bytes, (uint16_t)(vmax * 10.0f + 0.5f));
	/* v4.2.8 (2x7A) only acks a 5-byte payload: min(2) max(2) plus one more
	 * byte, which GETMINMAXMAINVOLTAGES also returns (0x14 on this unit).
	 * Measured 2026-10-11 with tools/bench_rev.py: the 4-byte form gets no
	 * ack at all, so this call had never set anything on that controller. */
	rc->buffer[bytes++] = rc->main_volt_extra;
	bytes += encode_checksum(rc->buffer, bytes);
	return send_cmd_wait_answer(rc, bytes, ROBOCLAW_ACK_BYTES, 0);
}

/* Small fixed-length reads used by the dashboard's Claw tab. Each: send
 * [address][cmd][crc], receive n data bytes + CRC. */
static int read_fixed(struct roboclaw *rc, uint8_t address, uint8_t cmd, int n)
{
	uint8_t bytes = 0;
	rc->buffer[bytes++] = address;
	rc->buffer[bytes++] = cmd;
	uint16_t crc = calculate_crc16(rc->buffer, bytes);
	return send_cmd_wait_answer(rc, bytes, n + 2, crc);
}

/* GETLBATT (25): logic battery, 0.1 V. */
int roboclaw_logic_battery_voltage(struct roboclaw *rc, uint8_t address, float *volts)
{
	int ret = read_fixed(rc, address, GETLBATT, 2);
	if (ret == ROBOCLAW_OK)
		*volts = decode_uint16(rc->buffer + 2) / 10.0f;
	return ret;
}

/* GETERROR (90): 32-bit status -- error and warning bits (firmware 4.x). */
int roboclaw_read_status(struct roboclaw *rc, uint8_t address, uint32_t *status)
{
	int ret = read_fixed(rc, address, GETERROR, 4);
	if (ret == ROBOCLAW_OK)
		*status = ((uint32_t)decode_uint16(rc->buffer + 2) << 16) | decode_uint16(rc->buffer + 4);
	return ret;
}

/* GETPINFUNCTIONS (75): S3, S4, S5, CTRL1, CTRL2 mode bytes. */
int roboclaw_read_pin_functions(struct roboclaw *rc, uint8_t address, uint8_t pins[5])
{
	int ret = read_fixed(rc, address, GETPINFUNCTIONS, 5);
	if (ret == ROBOCLAW_OK)
		memcpy(pins, rc->buffer + 2, 5);
	return ret;
}

/* GETMINMAXMAINVOLTAGES (59): [min:2][max:2][CRC:2]. */
int roboclaw_read_main_battery_limits(struct roboclaw *rc, uint8_t address, float *vmin, float *vmax)
{
	uint8_t bytes = 0;
	uint16_t crc;
	rc->buffer[bytes++] = address;
	rc->buffer[bytes++] = GETMINMAXMAINVOLTAGES;
	crc = calculate_crc16(rc->buffer, bytes);
	/* v4.2.8 answers min(2) max(2) extra(1) CRC(2) = 7 bytes, not the 6 the
	 * manual's 4-byte form implies. Try 7 first; fall back to 6 for firmware
	 * that sends the documented shape. */
	int ret = send_cmd_wait_answer(rc, bytes, 7, crc);
	if (ret == ROBOCLAW_OK)
		rc->main_volt_extra = rc->buffer[bytes + 4];
	else
		ret = send_cmd_wait_answer(rc, bytes, 6, crc);
	if (ret != ROBOCLAW_OK)
		return ret;
	*vmin = (float)decode_uint16(rc->buffer + bytes) / 10.0f;
	*vmax = (float)decode_uint16(rc->buffer + bytes + 2) / 10.0f;
	return ROBOCLAW_OK;
}

/* GETM1MAXCURRENT (135) / GETM2MAXCURRENT (136): max(4) + min(4) + CRC(2). */
int roboclaw_read_max_current(struct roboclaw *rc, uint8_t address, int motor, float *amps)
{
	uint8_t bytes = 0;
	uint16_t crc;
	rc->buffer[bytes++] = address;
	rc->buffer[bytes++] = (motor == 0) ? GETM1MAXCURRENT : GETM2MAXCURRENT;
	crc = calculate_crc16(rc->buffer, bytes);
	int ret = send_cmd_wait_answer(rc, bytes, 10, crc);
	if (ret != ROBOCLAW_OK)
		return ret;
	*amps = (float)decode_uint32_t(rc->buffer + bytes) / 100.0f;
	return ROBOCLAW_OK;
}

/* ── Reading what the RoboClaw ACTUALLY has ────────────────────────────────
 * Everything above writes settings.  These read them back out of the
 * controller, which is a different question and the one that matters when the
 * unit has been configured through Ion Studio: robot.conf's pol_l/enc_pol_r
 * describe what balance_bot does to the numbers, and say nothing about what
 * the RoboClaw does to them afterwards.  If the controller has a motor or an
 * encoder inverted internally, every sign argument made from robot.conf alone
 * is off by that inversion.
 */

/* READM1PID/READM2PID (55/56).
 * Reply: [P:4][I:4][D:4][QPPS:4][CRC:2] = 18 bytes.
 * Gains come back as fixed point x65536, the same scaling SETM1PID takes. */
int roboclaw_read_velocity_pid(struct roboclaw *rc, uint8_t address, int motor,
							   roboclaw_vel_pid_t *pid, uint32_t *qpps)
{
	uint8_t bytes = 0;
	uint16_t crc;
	int ret;

	rc->buffer[bytes++] = address;
	rc->buffer[bytes++] = (motor == 1) ? READM2PID : READM1PID;
	crc = calculate_crc16(rc->buffer, bytes);
	if ((ret = send_cmd_wait_answer(rc, bytes, 18, crc)) != ROBOCLAW_OK)
		return ret;

	pid->kp = (float)decode_uint32_t(rc->buffer + bytes) / 65536.0f;
	pid->ki = (float)decode_uint32_t(rc->buffer + bytes + 4) / 65536.0f;
	pid->kd = (float)decode_uint32_t(rc->buffer + bytes + 8) / 65536.0f;
	if (qpps)
		*qpps = decode_uint32_t(rc->buffer + bytes + 12);
	return ROBOCLAW_OK;
}

/* GETENCODERMODE (91).
 * Reply: [M1mode:1][M2mode:1][CRC:2] = 4 bytes.
 * Returned raw and undecoded on purpose -- the bit meanings vary by firmware
 * revision and guessing at them here would be worse than showing the byte. */
int roboclaw_read_encoder_mode(struct roboclaw *rc, uint8_t address,
							   uint8_t *m1_mode, uint8_t *m2_mode)
{
	uint8_t bytes = 0;
	uint16_t crc;
	int ret;

	rc->buffer[bytes++] = address;
	rc->buffer[bytes++] = GETENCODERMODE;
	crc = calculate_crc16(rc->buffer, bytes);
	if ((ret = send_cmd_wait_answer(rc, bytes, 4, crc)) != ROBOCLAW_OK)
		return ret;

	if (m1_mode)
		*m1_mode = rc->buffer[bytes];
	if (m2_mode)
		*m2_mode = rc->buffer[bytes + 1];
	return ROBOCLAW_OK;
}

/* GETCONFIG (99).
 * Reply: [config:2][CRC:2] = 4 bytes.  Raw, for the same reason as above. */
int roboclaw_read_config(struct roboclaw *rc, uint8_t address, uint16_t *cfg)
{
	uint8_t bytes = 0;
	uint16_t crc;
	int ret;

	rc->buffer[bytes++] = address;
	rc->buffer[bytes++] = GETCONFIG;
	crc = calculate_crc16(rc->buffer, bytes);
	if ((ret = send_cmd_wait_answer(rc, bytes, 4, crc)) != ROBOCLAW_OK)
		return ret;

	if (cfg)
		*cfg = decode_uint16(rc->buffer + bytes);
	return ROBOCLAW_OK;
}
