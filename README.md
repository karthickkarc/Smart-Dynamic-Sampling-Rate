Smart Dynamic Sampling Rate (Adaptive Patient Monitoring)
An ESP32 + FreeRTOS healthcare-monitoring simulation whose sensor sampling interval changes with the patient's condition. A doctor can override it from a web dashboard over MQTT.
Simulation only. Heart rate, SpO2 and stress level come from potentiometers in Wokwi. They are simulated values, not medical measurements. All thresholds are for demonstration and are not clinical criteria.
�
The preview was rendered from the real dashboard code with a stand-in MQTT client replaying a sample scenario (normal, warning, critical, recovery). Replace it with a screenshot of your own live run (see Screenshots).
1. Project overview
The ESP32 runs five FreeRTOS tasks. It watches simulated vitals continuously, decides how often to take and publish a sample (5 to 60 s), and shows everything on an SSD1306 OLED, LEDs, a buzzer and an MQTT dashboard.
2. Problem statement
Fixed-rate monitoring is a bad trade-off. A fast rate wastes power and bandwidth on a stable patient. A slow rate can miss a deterioration.
3. Objectives
Sample every 5 s when the patient is abnormal; relax toward 60 s when stable.
Let a doctor set the interval (5 to 60 s) at runtime without a reboot.
Never let the automatic controller override manual mode.
Keep local alarms working even when MQTT is down.
Demonstrate real FreeRTOS: tasks, queues, mutexes, queue waits with timeouts.
4. Proposed solution
Two timescales run side by side:
Loop
Rate
Purpose
Local monitoring
every 200 ms
classify status, drive LEDs/buzzer, so alarms never wait for the sampling interval
Sampling
every 5 to 60 s (adaptive)
the recorded/published sample (vitals to MQTT)
5. System architecture
flowchart LR
  subgraph ESP32
    P[Potentiometers HR / SpO2 / Stress] --> S[Sensor task]
    D[DHT22] --> S
    S --> C[Controller task]
    C --> S
    S --> M[MQTT task]
    C -.state.-> O[OLED task]
    C -.state.-> A[Alert task LEDs + buzzer]
  end
  M <--> B[(MQTT broker)]
  B <--> W[Web dashboard<br/>MQTT.js + Chart.js]
6. Hardware components (Wokwi)
ESP32 DevKit V1, DHT22, SSD1306 128x64 I2C OLED, 3 potentiometers (heart rate, SpO2, stress), green/yellow/red LEDs with 220 ohm resistors, buzzer.
7. GPIO pin configuration
Component
GPIO
DHT22 data
4
OLED SDA / SCL
21 / 22
Heart-rate pot
34
SpO2 pot
35
Stress pot
32
Green / Yellow / Red LED
25 / 26 / 27 (each through 220 ohm)
Buzzer
14
GPIO 34/35/32 are ADC1 pins, so they keep working while WiFi is active. The DHT22 and I2C lines need no external pull-ups in Wokwi; on real hardware add 4.7 to 10 kohm pull-ups on DHT data and SDA/SCL if your modules lack them.
8. Circuit diagram
The circuit is defined in wokwi/diagram.json; open it in Wokwi to see it. Add a screenshot as docs/circuit_diagram.png if you want it shown here.
9. FreeRTOS architecture
Task
Prio
Stack
Core
Role
alert
4
2 KB
1
LEDs and buzzer pattern, 25 ms loop, independent of sampling
sensor
3
4 KB
1
reads pots + DHT22, classifies status, takes samples
ctrl
3
4 KB
1
adaptive and manual interval logic
mqtt
2
8 KB
0
WiFi, MQTT, publish, receive commands, reconnect
display
1
4 KB
1
OLED refresh every 250 ms
The Arduino loop() task deletes itself; all work happens in the tasks above.
flowchart TB
  SENS[sensorTask] -- "ctrlQueue: EV_STATUS" --> CTRL[controllerTask]
  MQTTT[mqttTask] -- "ctrlQueue: mode / interval commands" --> CTRL
  CTRL -- "intervalQueue (len 1, overwrite)" --> SENS
  SENS -- "sensorQueue: SensorSample" --> MQTTT
  SENS -. "stateMutex: live values" .-> SHARED[(SharedState)]
  CTRL -. "stateMutex: interval, mode" .-> SHARED
  SHARED -.-> DISP[displayTask + oledMutex]
  SHARED -.-> ALERT[alertTask]
  SHARED -.-> MQTTT
10. Queue communication
Queue
Length
Item
Direction
sensorQueue
10
SensorSample (vitals, status, interval, mode)
sensor to MQTT
ctrlQueue
16
CtrlEvent (status / mode / manual interval)
sensor + MQTT to controller
intervalQueue
1
IntervalUpdate (interval, mode)
controller to sensor, written with xQueueOverwrite so it always holds the latest
No long delays. The sensor task waits on intervalQueue with a 200 ms timeout, so a new interval applies at once. The controller waits on ctrlQueue with a timeout equal to the time left on the stability timer. The MQTT task waits on sensorQueue for up to 100 ms. Mutexes: stateMutex guards the shared state; oledMutex guards the display. The PubSubClient is owned by the MQTT task alone (its callback runs inside that task), so it needs no lock.
11. Adaptive sampling algorithm
AUTO mode
  status WARNING or CRITICAL -> interval = 5 s immediately, restart stability timer
  status NORMAL for STABLE_PERIOD (15 s, configurable) -> step up once:
        5 -> 10 -> 15 -> 20 -> 30 -> 45 -> 60 s     (each step needs a fresh stable period)
MANUAL mode
  interval = last doctor command (5..60); the automatic rules are not applied
Anti-flapping: the status classifier has hysteresis (to leave an alarm a reading must be back inside the normal band by a margin: e.g. SpO2 at least 96 instead of 95, heart rate 62 to 98), and the stability timer restarts on any status change. If the interval is shortened below the time already elapsed, the next sample is taken immediately.
Simulation thresholds (edit the constants at the top of the .ino):

Normal
Warning (abnormal)
Critical
Heart rate
60 to 100
outside normal
<50 or >130
SpO2
>=95
<95
<90
Temperature (DHT22)
<=37.5
>37.5
>39.0
Stress (pot 3, 0 to 100 %)
<70
>=70
>=90
Patient status is the worst of the four.
12. Manual and automatic modes
Switch modes with the dashboard buttons. In manual mode the slider (5 to 60 s) plus Apply interval sends the command. In automatic mode the slider is locked and mirrors the ESP32's current interval. Switching manual to automatic keeps the current interval, then the adaptive rules take over. The dashboard shows a mode or interval only after the ESP32 reports it.
13. MQTT communication
Topics are <topicBase>/<name>:
Topic
Direction
Payload
Retained
heart_rate
ESP32 to dash
BPM
no
spo2
ESP32 to dash
%
no
body_temperature
ESP32 to dash
deg C, 1 decimal
no
patient_status
ESP32 to dash
NORMAL / WARNING / CRITICAL
yes
sampling_interval
ESP32 to dash
seconds
yes
sampling_mode
ESP32 to dash
AUTO / MANUAL
yes
automatic_mode
dash to ESP32
ON = AUTO, OFF = MANUAL
no
doctor_sampling_command
dash to ESP32
5 to 60 (manual mode only)
no
device_status (extra)
ESP32 to dash
online / offline (last-will)
yes
Vitals are published once per sample. Status and interval are also published the moment they change, so an alarm is not delayed by a 60 s interval. Out-of-range commands are rejected.
MQTT configuration (no secrets in Git)
The default is the free public broker broker.hivemq.com (no account, so no credentials). Public brokers are shared, so choose a unique topic prefix:
In wokwi/smart_sampling.ino set TOPIC_BASE (e.g. smartpatient/ece-rahul-4821).
Copy dashboard/config.example.js to dashboard/config.js and set the same topicBase.
config.js is in .gitignore. For a broker that needs login, fill MQTT_USER / MQTT_PASS and the dashboard's username / password locally only, and never commit them. The dashboard needs a broker that supports MQTT over WebSockets.
14. Dashboard
Vitals monitor strip, automatic/manual toggle, 5 to 60 s slider, current interval, last update, next expected update, MQTT and device status, Chart.js heart-rate/SpO2 trends, a sampling-interval step chart and an activity log (interval changes, abnormal conditions, automatic frequency increases, doctor commands). Chart times are the dashboard's receive time.
15-16. Screenshots
Dashboard: see the top of this README.
Wokwi simulation: run the project, take a screenshot and save it as docs/wokwi_simulation.png, then add ![Wokwi simulation](docs/wokwi_simulation.png) here.
17. Installation
Go to wokwi.com and create a new ESP32 project.
Replace sketch.ino with wokwi/smart_sampling.ino, diagram.json with wokwi/diagram.json, and libraries.txt with wokwi/libraries.txt.
Set TOPIC_BASE as described above.
Dashboard: copy dashboard/config.example.js to config.js, set topicBase, then open dashboard/index.html in a browser (or serve with python -m http.server).
(Optional local build: wokwi/platformio.ini and wokwi/wokwi.toml support the Wokwi VS Code extension.)
18. Running
Press Start simulation in Wokwi. The Serial Monitor shows [SENS], [CTRL] and [MQTT] logs. Open the dashboard; it should show MQTT connected and ESP32 online within a few seconds. Wokwi may run slower than real time, so the stability period can feel longer.
19. Testing procedure
Pot positions (diagram.json presets them; if they start elsewhere in your Wokwi version, drag them): heart rate 75 BPM is about 25 % of the pot, SpO2 98 % is about 93 %. Temperature is set by clicking the DHT22.
#
Scenario
Do
Expect
1
Normal
HR 75, SpO2 98, temp 36.8, AUTO
green LED; interval 5, 10, 15, 20, 30, 45, 60 s, one step per 15 s stable
2
Abnormal
SpO2 below 95
WARNING, yellow LED, interval 5 s at once
3
Critical
SpO2 below 90
CRITICAL, red LED, buzzer beeps, interval stays 5 s
4
Recovery
restore vitals
NORMAL, then stepwise increase after each stable period (hysteresis: SpO2 must reach 96)
5
Manual
dashboard: Manual, slider 20, Apply, then 45, Apply
OLED and dashboard show 20 s, then 45 s; no reboot
6
Mode switch
manual 30, switch to Automatic, make SpO2 < 95, restore
interval 5 s, then gradual increase from 5
7
MQTT failure
stop the broker/network (or set a wrong MQTT_HOST)
OLED shows MQTT:--; LEDs, buzzer and adaptive sampling keep working; serial shows "offline, sample not published"; reconnects every 5 s and resumes
20. Expected output
OLED:
SMART PATIENT MONITOR
---------------------
Heart Rate:  75 BPM
SpO2: 98 %
Temp: 36.8 C
Sampling: 20 sec
Mode: AUTO MQTT:OK
Status: NORMAL
