/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include "IrCam.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <string.h>
#include <math.h>
#include <mathlib/mathlib.h>
#include <px4_platform_common/log.h>

IrCam::IrCam(const char *port, unsigned baudrate) :
	ScheduledWorkItem(MODULE_NAME, px4::serial_port_to_wq(port)),
	ModuleParams(nullptr),
	_baudrate(baudrate)
{
	strncpy(_port, port, sizeof(_port) - 1);
	_port[sizeof(_port) - 1] = '\0';
}

IrCam::~IrCam()
{
	ScheduleClear();

	if (_fd >= 0) {
		::close(_fd);
	}

	perf_free(_cycle_perf);
	perf_free(_comms_error_perf);
}

int IrCam::init()
{
	// publish an initial invalid report so consumers see the topic immediately
	publishReport(hrt_absolute_time());

	ScheduleOnInterval(5_ms);
	return PX4_OK;
}

int IrCam::openPort()
{
	_fd = ::open(_port, O_RDWR | O_NOCTTY | O_NONBLOCK);

	if (_fd < 0) {
		return -1;
	}

	struct termios config {};

	if (tcgetattr(_fd, &config) < 0) {
		::close(_fd);
		_fd = -1;
		return -1;
	}

	// raw 8N1
	cfmakeraw(&config);

	speed_t speed;

	switch (_baudrate) {
	case 57600:   speed = B57600;   break;

	case 115200:  speed = B115200;  break;

	case 230400:  speed = B230400;  break;

#ifdef B460800

	case 460800:  speed = B460800;  break;
#endif
#ifdef B921600

	case 921600:  speed = B921600;  break;
#endif

	default:
		PX4_ERR("unsupported baudrate %u", _baudrate);
		::close(_fd);
		_fd = -1;
		return -1;
	}

	cfsetispeed(&config, speed);
	cfsetospeed(&config, speed);

	if (tcsetattr(_fd, TCSANOW, &config) < 0) {
		::close(_fd);
		_fd = -1;
		return -1;
	}

	tcflush(_fd, TCIOFLUSH);

	PX4_INFO("opened %s @ %u", _port, _baudrate);
	return PX4_OK;
}

bool IrCam::sendPayloadLock(bool lock)
{
	if (_fd < 0) {
		return false;
	}

	// raw 8 byte opcodes, not MSP framed
	static const uint8_t OPCODE_OPEN[8] {0x20, 0xD8, 0x0A, 0xB5, 0x74, 0x42, 0x20, 0x16};
	static const uint8_t OPCODE_LOCK[8] {0xC4, 0x0D, 0x41, 0x1D, 0x50, 0x02, 0xAC, 0x09};

	const uint8_t *opcode = lock ? OPCODE_LOCK : OPCODE_OPEN;
	const ssize_t written = ::write(_fd, opcode, sizeof(OPCODE_LOCK));

	if (written != (ssize_t)sizeof(OPCODE_LOCK)) {
		_lock_send_errors++;
		PX4_ERR("payload %s: wrote %d of %u bytes", lock ? "lock" : "open", (int)written, (unsigned)sizeof(OPCODE_LOCK));
		return false;
	}

	_lock_last = lock ? 1 : 0;
	_lock_commands_sent++;
	PX4_INFO("payload %s sent", lock ? "lock" : "open");
	return true;
}

void IrCam::feedByte(uint8_t byte)
{
	MspV2Parser::Frame frame;

	if (_parser.parse(byte, frame)) {
		if (frame.crc_ok) {
			handleFrame(frame);
		}
	}
}

void IrCam::handleFrame(const MspV2Parser::Frame &frame)
{
	// Note: no direction-marker check. The vendor wire framing was assumed
	// (spec caveat) and real hardware sends SpotsReport with a direction
	// byte other than '>' - CRC + function ID are the real gate.
	if (frame.function != MSP_FUNC_SPOTS_REPORT) {
		// Logger*/other messages: not needed for target tracking
		if (frame.function >= 310 && frame.function <= 316) {
			_logger_frames++;

		} else {
			_other_frames++;
			_last_other_function = frame.function;
		}

		return;
	}

	if (frame.size < 1) {
		return;
	}

	_spot_reports++;

	uint8_t count = frame.payload[0];

	if (count == 0) {
		_spot_reports_empty++;
		// keep the last dx/dy frozen for the ground display, but zero the score so
		// the heartbeat republish fails the core's score test and loss is declared
		_spot_score = 0;
		return;
	}

	if (count > MAX_SPOTS) {
		return;
	}

	if (frame.size < (uint16_t)(1 + SPOT_ENTRY_SIZE)) {
		// no complete first spot entry
		return;
	}

	// only spots[0] is used (camera reports a single tracked target in practice)
	const uint8_t *p = frame.payload + 1;

	const uint8_t spot_id = p[0];
	const uint8_t is_valid = p[1];
	const uint16_t x = (uint16_t)p[2] | ((uint16_t)p[3] << 8);
	const uint16_t y = (uint16_t)p[4] | ((uint16_t)p[5] << 8);

	uint32_t score = 0;

	for (int i = 0; i < 4; i++) {
		// low 32 bits of the u64 score, enough for diagnostics
		score |= (uint32_t)p[23 + i] << (8 * i);
	}

	_spots_received++;

	if (is_valid == 1) {
		// The camera reports columns mirrored relative to a standard image frame
		// (x increasing to the LEFT). Undo it here, at the source, so that
		// _dx_px keeps its documented "+right of centre" meaning and the pixel
		// row/column reconstruction in publishReport() stays valid for
		// DF_IRC_CX/CY and the k1 undistortion.
		//
		// Evidence (log_1_2026-8-17-11-13-22.ulg): with DF_IRC_ROT=2 the forward
		// axis converged (|offset_fwd| 0.178 -> 0.126 m) while the lateral axis
		// diverged (|offset_right| 0.064 -> 0.276 m), even though the commanded
		// thrust pointed at the beacon in 89-100% of samples. Forward-correct
		// plus lateral-inverted requires (angle_x, angle_y) = (+down, +right),
		// which none of the four DF_IRC_ROT rotations can produce - it needs a
		// reflection. Mirroring the column here supplies it; DF_IRC_ROT stays 2.
		//
		// Do NOT "fix" this by negating _dx_px below: that would break the
		// raw_x = dx_px + FRAME_WIDTH/2 reconstruction in publishReport(), so
		// DF_IRC_CX and the distortion model would be applied to a bogus
		// coordinate (harmless only while CX is exactly FRAME_WIDTH/2).
		//
		// Strictly, mirroring the column also mirrors the principal point:
		// DF_IRC_CX should become FRAME_WIDTH-1-CX = 617 rather than 618. That
		// 1 px (0.055 deg, ~1 mm at 1 m) is far below the beacon noise floor, so
		// it is left alone - but re-derive it if CX is ever calibrated off-centre.
		const uint16_t x_clamped = math::min(x, (uint16_t)(FRAME_WIDTH - 1));
		const uint16_t x_corrected = (uint16_t)(FRAME_WIDTH - 1 - x_clamped);

		_dx_px = (float)x_corrected - (float)FRAME_WIDTH / 2.f; // +right of center
		_dy_px = (float)y - (float)FRAME_HEIGHT / 2.f;  // +below center (image y-down)
		_spot_id = spot_id;
		_spot_score = score;
		_last_valid_spot_time = hrt_absolute_time();

		publishReport(_last_valid_spot_time);

	} else {
		_spots_not_valid++;
		// same as an empty report: dx/dy stay frozen, the score does not
		_spot_score = 0;
	}
}

void IrCam::publishReport(hrt_abstime now)
{
	const bool valid = (_last_valid_spot_time != 0) && (now - _last_valid_spot_time < STALE_TIMEOUT);

	ir_camera_report_s report{};
	report.frame_width = FRAME_WIDTH;
	report.frame_height = FRAME_HEIGHT;
	report.valid = valid;

	if (valid) {
		report.dx_px = _dx_px;
		report.dy_px = _dy_px;
		report.spot_id = _spot_id;
		report.spot_score = _spot_score;

	} else {
		// heartbeat with zeroed offsets: "no target", not "no driver"
		report.dx_px = 0.f;
		report.dy_px = 0.f;
	}

	report.angle_x = NAN;
	report.angle_y = NAN;

	const float f_x = _param_df_irc_fx.get();
	const float f_y = _param_df_irc_fy.get();

	if (valid && f_x > 1.f && f_y > 1.f) {
		// Brown-Conrady (single k1) undistortion on normalized image
		// coordinates, then pinhole angles about the principal ray.
		// Matches the validated companion-computer implementation.
		const float raw_x = report.dx_px + (float)FRAME_WIDTH / 2.f;
		const float raw_y = report.dy_px + (float)FRAME_HEIGHT / 2.f;

		const float xd = (raw_x - _param_df_irc_cx.get()) / f_x;
		const float yd = (raw_y - _param_df_irc_cy.get()) / f_y;

		const float k1 = _param_df_irc_k1.get();
		const float r2 = xd * xd + yd * yd;
		const float inverse_scale = 1.f - k1 * r2 + 3.f * k1 * k1 * r2 * r2;

		const float angle_right_img = atanf(xd * inverse_scale);  // +right in image
		const float angle_down_img = atanf(yd * inverse_scale);   // +down in image (toward image bottom)

		// image -> body (camera looking down). DF_IRC_ROT = camera yaw mounting:
		// 0: image top = body +X (nose)  -> forward = -down_img, right = +right_img
		// 1: +90 deg                     -> forward = -right_img, right = -down_img
		// 2: 180 deg                     -> forward = +down_img,  right = -right_img
		// 3: 270 deg                     -> forward = +right_img, right = +down_img
		switch (_param_df_irc_rot.get()) {
		default:
		case 0:
			report.angle_x = -angle_down_img;
			report.angle_y = angle_right_img;
			break;

		case 1:
			report.angle_x = -angle_right_img;
			report.angle_y = -angle_down_img;
			break;

		case 2:
			report.angle_x = angle_down_img;
			report.angle_y = -angle_right_img;
			break;

		case 3:
			report.angle_x = angle_right_img;
			report.angle_y = angle_down_img;
			break;
		}
	}

	report.timestamp = hrt_absolute_time();
	_report_pub.publish(report);
	_last_publish_time = now;

	publishDebugArray(report);
}

void IrCam::publishDebugArray(const ir_camera_report_s &report)
{
	if (_param_df_irc_dbg_en.get() == 0) {
		return;
	}

	// Ground side unpacks data[] by this layout (see IrCam.hpp). NaN angles are
	// passed through so the receiver can tell "intrinsics not configured" apart
	// from "angle is genuinely zero".
	debug_array_s dbg{};
	dbg.id = 0;
	static constexpr char NAME[] = "IRCAM";
	memcpy(dbg.name, NAME, sizeof(NAME));

	dbg.data[0] = report.dx_px;
	dbg.data[1] = report.dy_px;
	dbg.data[2] = report.angle_x;
	dbg.data[3] = report.angle_y;
	dbg.data[4] = report.valid ? 1.f : 0.f;
	dbg.data[5] = (float)report.spot_id;
	dbg.data[6] = (float)report.spot_score;

	_target_hold_status_sub.update(&_hold_status);
	const hrt_abstime now = hrt_absolute_time();

	if (_hold_status.timestamp != 0 && now - _hold_status.timestamp < 500_ms) {
		dbg.id = 2;
		dbg.data[7] = (float)_hold_status.state;
		dbg.data[8] = _hold_status.pred_n;
		dbg.data[9] = _hold_status.pred_e;
		dbg.data[10] = _hold_status.t_state;
		dbg.data[11] = (float)_hold_status.loss_kind;
		dbg.data[12] = _hold_status.height;
		// Layout 2: the controller's own estimate (hold error and beacon ground position, NED)
		// plus the yaw it was computed with, so the ground can show it nose-up.
		dbg.data[13] = _hold_status.offset_n;
		dbg.data[14] = _hold_status.offset_e;
		dbg.data[15] = _hold_status.beacon_n;
		dbg.data[16] = _hold_status.beacon_e;
		_vehicle_attitude_sub.update(&_attitude);
		dbg.data[17] = (_attitude.timestamp != 0 && now - _attitude.timestamp < 500_ms)
			       ? matrix::Eulerf(matrix::Quatf(_attitude.q)).psi() : NAN;
		dbg.data[18] = _hold_status.active ? 1.f : 0.f;
		dbg.data[19] = _hold_status.beacon_valid ? 1.f : 0.f;
		dbg.data[20] = _hold_status.meas_n;
		dbg.data[21] = _hold_status.meas_e;
		dbg.data[22] = _hold_status.meas_valid ? 1.f : 0.f;
	}

	dbg.timestamp = now;
	_debug_array_pub.publish(dbg);
}

void IrCam::Run()
{
	perf_begin(_cycle_perf);

	if (_parameter_update_sub.updated()) {
		parameter_update_s pupdate;
		_parameter_update_sub.copy(&pupdate);
		updateParams();
	}

	// every command is transmitted, newest last; one that arrives before the
	// port is open waits for it
	payload_lock_command_s lock_cmd;

	while (_payload_lock_command_sub.update(&lock_cmd)) {
		if (!sendPayloadLock(lock_cmd.lock)) {
			_lock_pending = lock_cmd.lock ? 1 : 0;

		} else {
			_lock_pending = -1;
		}
	}

	if (_fd < 0) {
		if (openPort() != PX4_OK) {
			// port not available yet; retry on next cycles
			perf_count(_comms_error_perf);
			perf_end(_cycle_perf);
			return;
		}
	}

	if (_lock_pending >= 0 && sendPayloadLock(_lock_pending == 1)) {
		_lock_pending = -1;
	}

	// drain everything available this cycle
	uint8_t buf[256];

	for (int reads = 0; reads < 8; reads++) {
		int n = ::read(_fd, buf, sizeof(buf));

		if (n <= 0) {
			break;
		}

		_bytes_received += n;

		for (int i = 0; i < n; i++) {
			feedByte(buf[i]);
		}
	}

	// low-rate heartbeat so consumers always see a fresh timestamp,
	// and valid drops to false on staleness
	const hrt_abstime now = hrt_absolute_time();

	if (now - _last_publish_time >= HEARTBEAT_INTERVAL) {
		publishReport(now);
	}

	perf_end(_cycle_perf);
}

void IrCam::print_info()
{
	PX4_INFO("port: %s @ %u baud (fd %d)", _port, _baudrate, _fd);
	PX4_INFO("bytes: %lu, frames ok: %lu, crc errors: %lu, spots: %lu",
		 (unsigned long)_bytes_received,
		 (unsigned long)_parser.framesOk(),
		 (unsigned long)_parser.crcErrors(),
		 (unsigned long)_spots_received);
	PX4_INFO("frames by type: spot reports: %lu (empty: %lu, not-valid spots: %lu), logger: %lu, other: %lu (last func %u)",
		 (unsigned long)_spot_reports,
		 (unsigned long)_spot_reports_empty,
		 (unsigned long)_spots_not_valid,
		 (unsigned long)_logger_frames,
		 (unsigned long)_other_frames,
		 _last_other_function);

	PX4_INFO("payload lock: last sent %s, commands sent: %lu, send errors: %lu%s",
		 _lock_last < 0 ? "none" : (_lock_last ? "lock" : "open"),
		 (unsigned long)_lock_commands_sent, (unsigned long)_lock_send_errors,
		 _lock_pending >= 0 ? ", one pending" : "");

	const hrt_abstime now = hrt_absolute_time();

	if (_last_valid_spot_time != 0) {
		PX4_INFO("last valid spot: %.3f s ago, dx=%.1f px dy=%.1f px (id %u, score %lu)",
			 (double)((now - _last_valid_spot_time) / 1e6),
			 (double)_dx_px, (double)_dy_px, _spot_id, (unsigned long)_spot_score);

	} else {
		PX4_INFO("no valid spot received yet");
	}

	perf_print_counter(_cycle_perf);
	perf_print_counter(_comms_error_perf);
}
