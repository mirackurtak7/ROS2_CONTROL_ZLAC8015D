#include "zlac8015d_hardware/zlac8015d_driver.hpp"
#include <modbus/modbus-rtu.h>
#include <iostream>
#include <cstring>
#include <cerrno>

namespace zlac8015d_hardware
{

ZLAC8015DDriver::ZLAC8015DDriver()
: modbus_ctx_(nullptr), connected_(false), slave_id_(1)
{
}

ZLAC8015DDriver::~ZLAC8015DDriver()
{
  disconnect();
}

bool ZLAC8015DDriver::connect(const std::string & port_name, int baud_rate, int slave_id)
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (connected_) {
    disconnect();
  }

  slave_id_ = slave_id;

  // Create Modbus RTU context
  modbus_ctx_ = modbus_new_rtu(port_name.c_str(), baud_rate, 'N', 8, 1);
  if (modbus_ctx_ == nullptr) {
    std::cerr << "Failed to create Modbus RTU context: " << modbus_strerror(errno) << std::endl;
    return false;
  }

  // Set RS485 mode (if supported)
  // Note: This may need adjustment based on your RS485 adapter
  if (modbus_rtu_set_serial_mode(modbus_ctx_, MODBUS_RTU_RS485) != 0) {
    // If RS485 mode is not supported, continue with standard mode
    // This is not critical for basic functionality
  }

  // Set slave ID
  if (modbus_set_slave(modbus_ctx_, slave_id) != 0) {
    std::cerr << "Failed to set Modbus slave ID: " << modbus_strerror(errno) << std::endl;
    modbus_free(modbus_ctx_);
    modbus_ctx_ = nullptr;
    return false;
  }

  // Set response timeout
  modbus_set_response_timeout(modbus_ctx_, 0, 500000);  // 500ms timeout

  // Connect to the device
  if (modbus_connect(modbus_ctx_) != 0) {
    std::cerr << "Failed to connect to Modbus device: " << modbus_strerror(errno) << std::endl;
    modbus_free(modbus_ctx_);
    modbus_ctx_ = nullptr;
    return false;
  }

  connected_ = true;
  return true;
}

void ZLAC8015DDriver::disconnect()
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (modbus_ctx_ != nullptr) {
    modbus_close(modbus_ctx_);
    modbus_free(modbus_ctx_);
    modbus_ctx_ = nullptr;
  }

  connected_ = false;
}

bool ZLAC8015DDriver::isConnected() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return connected_;
}

bool ZLAC8015DDriver::setVelocityMode()
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (!connected_) {
    return false;
  }

  // Set Control Mode to Velocity Mode (3)
  // Register 0x200E: 1=Position, 3=Velocity, 4=Torque
  return writeRegister(REG_CONTROL_MODE, 3);
}

bool ZLAC8015DDriver::enableMotor()
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (!connected_) {
    return false;
  }

  // Enable motor: write 0x06 to Control Word (0x200D)
  // 0x00 = Disable, 0x06 = Enable
  return writeRegister(REG_CONTROL_WORD, 0x06);
}

bool ZLAC8015DDriver::enableMotor(int channel)
{
  // Legacy interface - motor is enabled globally
  (void)channel;  // Unused parameter
  return enableMotor();
}

bool ZLAC8015DDriver::disableMotor()
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (!connected_) {
    return false;
  }

  // Disable motor: write 0x00 to Control Word (0x200D)
  // 0x00 = Disable, 0x06 = Enable
  return writeRegister(REG_CONTROL_WORD, 0x00);
}

bool ZLAC8015DDriver::disableMotor(int channel)
{
  // Legacy interface - motor is disabled globally
  (void)channel;  // Unused parameter
  return disableMotor();
}

bool ZLAC8015DDriver::setVelocity(int channel, double rpm)
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (!connected_) {
    return false;
  }

  // Convert RPM to register value (0.1 RPM unit)
  // Example: 10.0 RPM = 100 in register (10.0 * 10 = 100)
  // Register accepts signed 16-bit value, so max is ±3276.7 RPM
  int16_t rpm_reg_value = static_cast<int16_t>(rpm * 10.0);

  // Select register based on channel
  // LEFT (channel 0): 0x203A, RIGHT (channel 1): 0x203B
  int reg_address = (channel == 0) ? REG_VELOCITY_CMD_LEFT : REG_VELOCITY_CMD_RIGHT;
  
  // Write as 16-bit signed register
  return writeRegister(reg_address, static_cast<uint16_t>(rpm_reg_value));
}

bool ZLAC8015DDriver::getVelocity(int channel, double & rpm)
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (!connected_) {
    return false;
  }

  // Read velocity from channel-specific register
  // LEFT (channel 0): 0x20AB, RIGHT (channel 1): 0x20AC
  // Register value is in 0.1 RPM units, so divide by 10
  int reg_address = (channel == 0) ? REG_VELOCITY_FB_LEFT : REG_VELOCITY_FB_RIGHT;
  uint16_t rpm_raw = 0;
  
  if (readRegister(reg_address, rpm_raw)) {
    // Convert signed 16-bit value and divide by 10
    // Handle two's complement for negative values
    int16_t rpm_tenth = static_cast<int16_t>(rpm_raw);
    rpm = static_cast<double>(rpm_tenth) / 10.0;
    return true;
  }

  return false;
}

bool ZLAC8015DDriver::getEncoderTicks(int channel, int32_t & ticks)
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (!connected_) {
    return false;
  }

  if (modbus_ctx_ == nullptr) {
    return false;
  }

  // Read encoder position from channel-specific registers
  // LEFT (channel 0): 0x2029 (high) + 0x202A (low)
  // RIGHT (channel 1): 0x202B (high) + 0x202C (low)
  int reg_address_high = (channel == 0) ? REG_ENCODER_LEFT_H : REG_ENCODER_RIGHT_H;
  
  uint16_t regs[2];
  int result = modbus_read_registers(modbus_ctx_, reg_address_high, 2, regs);
  
  if (result == 2) {
    // Combine high and low words into 32-bit signed integer
    // High word (regs[0]) is upper 16 bits, Low word (regs[1]) is lower 16 bits
    // Handle two's complement for negative values
    ticks = (static_cast<int32_t>(regs[0]) << 16) | static_cast<int32_t>(regs[1]);
    return true;
  }

  std::cerr << "Failed to read encoder position for channel " << channel 
            << ": " << modbus_strerror(errno) << std::endl;
  return false;
}

bool ZLAC8015DDriver::getFeedback(int channel, double & rpm, int32_t & ticks)
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (!connected_) {
    return false;
  }

  bool success = true;
  success &= getVelocity(channel, rpm);
  success &= getEncoderTicks(channel, ticks);

  return success;
}

bool ZLAC8015DDriver::setSyncVelocity(double left_rpm, double right_rpm)
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (!connected_) {
    return false;
  }

  if (modbus_ctx_ == nullptr) {
    return false;
  }

  // Convert RPM to register values (0.1 RPM unit)
  int16_t left_rpm_reg = static_cast<int16_t>(left_rpm * 10.0);
  int16_t right_rpm_reg = static_cast<int16_t>(right_rpm * 10.0);

  // Write both motors synchronously starting from 0x203A
  // This prevents drift when moving straight
  uint16_t regs[2];
  regs[0] = static_cast<uint16_t>(left_rpm_reg);
  regs[1] = static_cast<uint16_t>(right_rpm_reg);

  int result = modbus_write_registers(modbus_ctx_, REG_VELOCITY_CMD_LEFT, 2, regs);

  if (result == 2) {
    return true;
  }

  std::cerr << "Failed to write sync velocity: " << modbus_strerror(errno) << std::endl;
  return false;
}

bool ZLAC8015DDriver::readRegister(int reg_address, uint16_t & value)
{
  if (modbus_ctx_ == nullptr) {
    return false;
  }

  uint16_t reg_value = 0;
  int result = modbus_read_registers(modbus_ctx_, reg_address, 1, &reg_value);

  if (result == 1) {
    value = reg_value;
    return true;
  }

  std::cerr << "Failed to read register 0x" << std::hex << reg_address
            << ": " << modbus_strerror(errno) << std::endl;
  return false;
}

bool ZLAC8015DDriver::writeRegister(int reg_address, uint16_t value)
{
  if (modbus_ctx_ == nullptr) {
    return false;
  }

  int result = modbus_write_register(modbus_ctx_, reg_address, value);

  if (result == 1) {
    return true;
  }

  std::cerr << "Failed to write register 0x" << std::hex << reg_address
            << ": " << modbus_strerror(errno) << std::endl;
  return false;
}

bool ZLAC8015DDriver::read32BitRegister(int reg_address, int32_t & value)
{
  if (modbus_ctx_ == nullptr) {
    return false;
  }

  uint16_t regs[2];
  int result = modbus_read_registers(modbus_ctx_, reg_address, 2, regs);

  if (result == 2) {
    // Combine two 16-bit registers into 32-bit value
    // Assuming big-endian (high word first)
    value = (static_cast<int32_t>(regs[0]) << 16) | regs[1];
    return true;
  }

  std::cerr << "Failed to read 32-bit register 0x" << std::hex << reg_address
            << ": " << modbus_strerror(errno) << std::endl;
  return false;
}

bool ZLAC8015DDriver::write32BitRegister(int reg_address, int32_t value)
{
  if (modbus_ctx_ == nullptr) {
    return false;
  }

  // Split 32-bit value into two 16-bit registers
  // Assuming big-endian (high word first)
  uint16_t regs[2];
  regs[0] = static_cast<uint16_t>((value >> 16) & 0xFFFF);
  regs[1] = static_cast<uint16_t>(value & 0xFFFF);

  int result = modbus_write_registers(modbus_ctx_, reg_address, 2, regs);

  if (result == 2) {
    return true;
  }

  std::cerr << "Failed to write 32-bit register 0x" << std::hex << reg_address
            << ": " << modbus_strerror(errno) << std::endl;
  return false;
}

}  // namespace zlac8015d_hardware

