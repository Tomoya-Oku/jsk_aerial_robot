#ifndef SPINAL_SERVO_CALIBRATION_H
#define SPINAL_SERVO_CALIBRATION_H

#include <stdint.h>

namespace spinal_calibration {
enum Status : uint8_t {
  OK, INVALID_ID, BUS_FAULT, ACTIVE_CONTROL, TORQUE_ON, UNSUPPORTED,
  OUT_OF_RANGE, IO_ERROR, WRITE_FAILED, UNCONFIRMED, BUSY
};

struct Result {
  Status status;
  int32_t offset = 0;
  int32_t position = 0;
  explicit Result(Status status) : status(status) {}
};

// Use the reported position and existing offset to avoid temporarily zeroing EEPROM.
template <class Bus>
Result calibrate(Bus& bus, int16_t reference)
{
  constexpr uint16_t model_address = 0, mode_address = 11, offset_address = 20;
  constexpr uint16_t torque_address = 64, error_address = 70, position_address = 132;
  uint32_t torque, model, mode, error, old_offset, position;
  if (!bus.read(torque_address, 1, torque)) return Result(IO_ERROR);
  if (torque) return Result(TORQUE_ON);
  if (!bus.read(model_address, 2, model) || !bus.read(mode_address, 1, mode))
    return Result(IO_ERROR);
  if (model != 1020 || (mode != 0 && mode != 3 && mode != 4)) return Result(UNSUPPORTED);
  if (!bus.read(error_address, 1, error)) return Result(IO_ERROR);
  if (error) return Result(BUS_FAULT);
  if (!bus.read(offset_address, 4, old_offset) || !bus.read(position_address, 4, position))
    return Result(IO_ERROR);

  const int64_t new_offset = static_cast<int64_t>(static_cast<int32_t>(old_offset)) +
                             reference - static_cast<int32_t>(position);
  const int32_t limit = mode == 3 ? 1024 : 1044479;
  if (new_offset < -limit || new_offset > limit) return Result(OUT_OF_RANGE);
  const auto requested = static_cast<uint32_t>(new_offset);
  uint32_t actual = old_offset;
  if (requested != old_offset &&
      (!bus.write(offset_address, 4, requested) ||
       !bus.read(offset_address, 4, actual) || actual != requested ||
       !bus.read(position_address, 4, position))) {
    // The write may have reached EEPROM even when its verification timed out.
    if (bus.read(offset_address, 4, actual) && actual == old_offset) return Result(WRITE_FAILED);
    if (bus.write(offset_address, 4, old_offset) &&
        bus.read(offset_address, 4, actual) && actual == old_offset) return Result(WRITE_FAILED);
    return Result(UNCONFIRMED);
  }

  Result result(OK);
  result.offset = static_cast<int32_t>(requested);
  result.position = static_cast<int32_t>(position);
  return result;
}
}  // namespace spinal_calibration
#endif
