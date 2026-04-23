Build a complete ESP32-S2 Arduino program for an autonomous maze-solving robot with the following hardware:

COMPONENTS:
- ESP32-S2 microcontroller
- L293D motor driver
- Two 60 RPM DC motors (differential drive)
- 5-channel IR sensor array (CTRT5000)
- Power via regulated supply

PIN MAPPING (assume customizable):
- IR sensors: 5 digital pins (LEFT2, LEFT1, CENTER, RIGHT1, RIGHT2)
- Motor driver:
  - IN1, IN2 → Left motor direction
  - IN3, IN4 → Right motor direction
  - ENA, ENB → PWM speed control

REQUIREMENTS:

1. LINE + MAZE SOLVING:
- Follow line using 5 IR sensors
- Use weighted error or basic PID (keep simple but stable)
- Detect junctions:
  - Left available
  - Right available
  - Straight available
- Use decision priority:
  - LEFT > STRAIGHT > RIGHT (default maze solving rule)
 ### also add Theme Detection: which helps the bot to continue its path if the path turn from black to white or vice versa . 

2. DISCONTINUOUS LINE HANDLING:
- If all sensors read NO LINE:
  - Move straight for 2 cm (time-based approximation)
  - Re-check sensors
  - If still no line: Backtrack .
- Resume line tracking once detected
### also if all five sensors detect total black or white stop bot (whichever theme road following in that instance .)

3. MOTOR CONTROL:
- Smooth PWM-based speed control
- Add slight correction for drift
- Functions required:
  - moveForward()
  - turnLeft()
  - turnRight()
  - stopBot()

4. MEMORY SYSTEM:
- Store moves in an array:
  - 'L', 'R', 'S', 'B' (backtrack)
- Optimize path by removing:
  - L + B + R patterns
- Limit memory size (e.g., 200 steps)

5. BACKEND COMMUNICATION (Node + Express):
- ESP32 should send HTTP POST requests:
  Endpoint: http://<server-ip>:3000/update
  Payload:
  {
    "move": "L/R/S",
    "timestamp": millis(),
    "sensor": [values],
    "position_estimate": step_count
  }

- If memory is near full:
  - Pause movement
  - Call API: /getNextMove
  - Wait for response:
    { "action": "L/R/S" }
  - Execute returned move

6. REAL-TIME TRACKING:
- Maintain step counter
- Estimate position using:
  - Step count + direction
- Send updates periodically (every decision point)

7. FAIL SAFETY:
- If no response from server:
  - Continue local decision logic
- Add timeout handling

8. CODE STRUCTURE:
- Modular functions:
  - readSensors()
  - detectJunction()
  - handleLostLine()
  - decideMove()
  - sendToServer()
- Use WiFi library for ESP32-S2

9. DEBUG:
- Serial logs for:
  - Sensor values
  - Decisions
  - API responses

OUTPUT:
- Complete Arduino code
- Clear pin definitions at top
- Easy to modify constants (speed, delay, thresholds)