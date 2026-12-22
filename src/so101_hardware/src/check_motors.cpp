#include "so101_hardware/feetech_bus.hpp"

#include <iomanip>
#include <iostream>
#include <string>

using namespace so101_hardware;

int main(int argc, char ** argv)
{
  const std::string port =
    argc > 1 ? argv[1] : "/dev/ttyACM0";

  try
  {
    FeetechBus bus;

    const std::string calibration_file =
      argc > 2 ? argv[2] : default_calibration_path();

    bus.open_port(port, calibration_file);

    const auto & motors = bus.motors();

    std::cout << "\nSO-101 READ-ONLY MOTOR CHECK\n";
    std::cout << "Port: " << port << "\n";
    std::cout << "Calibration: "
          << calibration_file
          << "\n";    
    std::cout << "Baud rate: 1000000\n\n";

    bool ready = true;

    for (const auto & motor : motors)
    {
      const auto identity = bus.identify(motor.id);
      const auto state = bus.feedback(motor.id);

      const double radians =
        ticks_to_radians(motor, state.position);

      const double degrees =
        radians_to_degrees(radians);

      std::cout << "------------------------------\n";

      std::cout << "Joint:       " << motor.name << "\n";
      std::cout << "ID:          " << identity.id << "\n";
      std::cout << "Model:       " << identity.model << "\n";
      std::cout << "Min ticks:   " << identity.minimum << "\n";
      std::cout << "Max ticks:   " << identity.maximum << "\n";
      std::cout << "Offset:      " << identity.offset << "\n";
      std::cout << "Position:    " << state.position << "\n";

      std::cout << std::fixed << std::setprecision(3);

      std::cout << "Radians:     " << radians << "\n";
      std::cout << "Degrees:     " << degrees << "\n";
      std::cout << "Voltage:     " << state.voltage << " V\n";
      std::cout << "Temperature: " << state.temperature << " C\n";
      std::cout << "Status:      " << state.status << "\n";

      std::cout << "Torque:      "
                << (state.torque == 0 ? "OFF" : "ON")
                << "\n";

      try
      {
        bus.verify(motor);
        std::cout << "Calibration: MATCH\n";
      }
      catch (const std::exception & e)
      {
        std::cout << "WARNING: " << e.what() << "\n";
        ready = false;
      }

      if (state.torque != 0 ||
          state.status != 0 ||
          state.temperature >= 60 ||
          state.position < 0 ||
          state.position > 4095)
      {
        ready = false;
      }

      if (state.position < motor.min_tick ||
          state.position > motor.max_tick)
      {
        std::cout << "WARNING: Outside calibrated travel\n";
      }
    }

    std::cout << "\n------------------------------\n";

    if (ready)
    {
      std::cout << "All six motors responded.\n";
      std::cout << "Torque is OFF.\n";
      std::cout << "Read-only mirror checks passed.\n";
      return 0;
    }

    std::cout << "Review warnings before manual movement.\n";
    return 2;
  }
  catch (const std::exception & e)
  {
    std::cerr << "ERROR: " << e.what() << "\n";
    return 1;
  }
}