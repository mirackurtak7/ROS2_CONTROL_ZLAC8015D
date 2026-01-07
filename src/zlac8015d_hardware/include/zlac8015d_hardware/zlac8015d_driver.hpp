#ifndef ZLAC8015D_HARDWARE__ZLAC8015D_DRIVER_HPP_
#define ZLAC8015D_HARDWARE__ZLAC8015D_DRIVER_HPP_

#include <modbus/modbus.h>
#include <string>
#include <mutex>
#include <memory>

namespace zlac8015d_hardware
{

/**
 * @brief Low-level driver for ZLAC8015D Dual Channel Servo Driver
 * 
 * This class handles RS485 communication via Modbus RTU protocol
 * using libmodbus library.
 */
class ZLAC8015DDriver
{
public:
  ZLAC8015DDriver();
  ~ZLAC8015DDriver();

  /**
   * @brief Connect to the motor driver via RS485
   * @param port_name Serial port name (e.g., "/dev/ttyUSB0")
   * @param baud_rate Baud rate (default: 115200)
   * @param slave_id Modbus slave ID (default: 1)
   * @return true if connection successful, false otherwise
   */
  bool connect(const std::string & port_name, int baud_rate = 115200, int slave_id = 1);

  /**
   * @brief Disconnect from the motor driver
   */
  void disconnect();

  /**
   * @brief Check if driver is connected
   * @return true if connected, false otherwise
   */
  bool isConnected() const;

  /**
   * @brief Set control mode to velocity mode
   * @return true if successful, false otherwise
   */
  bool setVelocityMode();

  /**
   * @brief Enable the motor (sets Control Word to 0x06)
   * @return true if successful, false otherwise
   */
  bool enableMotor();

  /**
   * @brief Enable the motor (legacy interface for compatibility)
   * @param channel Channel number (ignored, motor is enabled globally)
   * @return true if successful, false otherwise
   */
  bool enableMotor(int channel);

  /**
   * @brief Disable the motor (sets Control Word to 0x00)
   * @return true if successful, false otherwise
   */
  bool disableMotor();

  /**
   * @brief Disable the motor (legacy interface for compatibility)
   * @param channel Channel number (ignored, motor is disabled globally)
   * @return true if successful, false otherwise
   */
  bool disableMotor(int channel);

  /**
   * @brief Set motor velocity in RPM
   * @param channel Channel number (0 for left, 1 for right)
   * @param rpm Target RPM value
   * @return true if successful, false otherwise
   */
  bool setVelocity(int channel, double rpm);

  /**
   * @brief Get motor velocity feedback in RPM
   * @param channel Channel number (0 for left, 1 for right)
   * @param rpm Output RPM value
   * @return true if successful, false otherwise
   */
  bool getVelocity(int channel, double & rpm);

  /**
   * @brief Get encoder position in ticks
   * @param channel Channel number (0 for left, 1 for right)
   * @param ticks Output encoder ticks value
   * @return true if successful, false otherwise
   */
  bool getEncoderTicks(int channel, int32_t & ticks);

  /**
   * @brief Get both velocity and encoder feedback
   * @param channel Channel number (0 for left, 1 for right)
   * @param rpm Output RPM value
   * @param ticks Output encoder ticks value
   * @return true if successful, false otherwise
   */
  bool getFeedback(int channel, double & rpm, int32_t & ticks);

  /**
   * @brief Set velocity for both motors synchronously (recommended for straight movement)
   * @param left_rpm Left motor RPM
   * @param right_rpm Right motor RPM
   * @return true if successful, false otherwise
   */
  bool setSyncVelocity(double left_rpm, double right_rpm);

private:
  modbus_t * modbus_ctx_;
  bool connected_;
  int slave_id_;
  mutable std::mutex mutex_;

  // Modbus RTU Register Map (Official ZLAC8015D Documentation)
  // All addresses in Hex format
  
  // Control Registers (Write)
  static constexpr int REG_CONTROL_MODE = 0x200E;        // Control Mode: 1=Position, 3=Velocity, 4=Torque
  static constexpr int REG_CONTROL_WORD = 0x200D;         // Control Word: 0x00=Disable, 0x06=Enable
  static constexpr int REG_VELOCITY_CMD_LEFT = 0x203A;    // Set Target Velocity Left (0.1 RPM unit)
  static constexpr int REG_VELOCITY_CMD_RIGHT = 0x203B;  // Set Target Velocity Right (0.1 RPM unit)
  static constexpr int REG_ACCELERATION_TIME = 0x2080;     // Acceleration Time (ms)
  static constexpr int REG_DECELERATION_TIME = 0x2081;   // Deceleration Time (ms)
  
  // Feedback Registers (Read)
  static constexpr int REG_VELOCITY_FB_LEFT = 0x20AB;    // Left Motor Velocity (0.1 RPM unit)
  static constexpr int REG_VELOCITY_FB_RIGHT = 0x20AC;   // Right Motor Velocity (0.1 RPM unit)
  static constexpr int REG_BUS_VOLTAGE = 0x20A7;         // Bus Voltage (x0.1 V)
  static constexpr int REG_OUTPUT_CURRENT = 0x20A8;      // Output Current (x0.01 A)
  static constexpr int REG_ENCODER_LEFT_H = 0x2029;      // Encoder Count Left High (16-bit)
  static constexpr int REG_ENCODER_LEFT_L = 0x202A;      // Encoder Count Left Low (16-bit)
  static constexpr int REG_ENCODER_RIGHT_H = 0x202B;      // Encoder Count Right High (16-bit)
  static constexpr int REG_ENCODER_RIGHT_L = 0x202C;     // Encoder Count Right Low (16-bit)
  static constexpr int REG_ERROR_CODE = 0x2000;          // Error Code

  /**
   * @brief Read 16-bit register
   */
  bool readRegister(int reg_address, uint16_t & value);

  /**
   * @brief Write 16-bit register
   */
  bool writeRegister(int reg_address, uint16_t value);

  /**
   * @brief Read 32-bit register (two consecutive 16-bit registers)
   */
  bool read32BitRegister(int reg_address, int32_t & value);

  /**
   * @brief Write 32-bit value (two consecutive 16-bit registers)
   */
  bool write32BitRegister(int reg_address, int32_t value);
};

}  // namespace zlac8015d_hardware

#endif  // ZLAC8015D_HARDWARE__ZLAC8015D_DRIVER_HPP_

