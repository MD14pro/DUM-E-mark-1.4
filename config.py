"""
config.py
=========
DUM-E (LibBot v5) Configuration & Real-World Hardware Specifications.
Updated for:
  - Arduino UNO Q 2GB (ABX00162: QRB2210 Linux MPU + STM32U585 3.3V MCU)
  - Vertical Z-Lift (NEMA 17 + 600mm 4-Start T8 Lead Screw + 4x LM8UU + 2x 8mm Rods)
  - 2-Servo Horizontal Book Puller + Parallel Gripper (2x MG996R Direct PWM)
  - Fast Heavy Drive Base (4x Johnson 12V 300RPM + 80mm Mecanum + 2x L298N + 3S 30C LiPo)
  - Real Almari Dimensions (2'9" W x 3'00" H 2-Rack Section)
"""
import math

# --------------------------------------------------------------- scene names
ROBOT_NAME = 'LibBot'
SOURCE_SHELF = 'Cupboard_1'
RETURN_SHELF = 'Cupboard_2'
DROP_SPOT = '/Drop_Spot'
DROP_TABLE = '/Drop_Table'

# Mechanism mode: 'zlift' (new 1kg fast Z-Lift) or '4dof' (legacy scene fallback)
MECHANISM_MODE = 'zlift'

CATALOG = {
    'AC':   {'title': 'Analog Circuits'},
    'EDC':  {'title': 'Electronic Devices and Circuits'},
    'NT':   {'title': 'Network Theory'},
    'ADC':  {'title': 'Analog and Digital Communication'},
    'FOC':  {'title': 'Fiber Optic Communications'},
    'RASC': {'title': 'Radar and Satellite Communications'},
    'ES':   {'title': 'Embedded Systems'},
    'CS':   {'title': 'Control Systems'},
    'IOT':  {'title': 'Internet of Things'},
    'CN':   {'title': 'Computer Networks'},
}

# --------------------------------------------------------------- book & contact physics
BOOK_SIZE = (0.15, 0.040, 0.210)    # x (depth), y (thickness), z (height)
BOOK_MASS = 1.00                    # Up to 1.0 kg real textbook payload
BOOK_FRICTION = 0.90
FINGER_FRICTION = 1.20

# --------------------------------------------------------------- real almari (cupboard) dimensions (m)
# Verified from user's measured sketch:
#   Outer Width: 2'9" (83.8cm), Inner Width: 2'7" (78.7cm), Total 2-rack Height: 3'00" (91.4cm)
#   Bottom->Top: 6.5" kickplate + 1' Rack 1 + 5" divider + 1' Rack 2 + 0.5" top lip
ALMARI_OUTER_W = 0.8382
ALMARI_INNER_W = 0.7874
ALMARI_TOTAL_H = 0.9144
ALMARI_KICKPLATE_H = 0.1651         # 6.5" (16.51 cm) -> Rack 1 floor Z
ALMARI_RACK1_H = 0.3048             # 1'0" (30.48 cm)
ALMARI_DIVIDER_H = 0.1270           # 5.0" (12.70 cm)
ALMARI_RACK2_FLOOR_Z = 0.5969       # 23.5" (59.69 cm) -> Rack 2 floor Z
ALMARI_RACK2_H = 0.3048             # 1'0" (30.48 cm)
ALMARI_TOP_LIP_H = 0.0127           # 0.5" (1.27 cm)

# Front approach vectors
FRONT = {
    'Cupboard_1': (-1.0, 0.0),
    'Cupboard_2': (-1.0, 0.0),
    'Drop_Table': (1.0, 0.0),
}
WALLS = []
HUB = (0.0, 0.0)
HOME_DOCK_NAME = 'Home_Dock'
HOME_DOCK_POS = (-0.85, -0.82, 0.0)                 # Side standby charging/parking bay (x, y, yaw)
SPAWN = HOME_DOCK_POS

# --------------------------------------------------------------- chassis & mecanum base (35 x 30 cm)
BODY_SIZE = (0.35, 0.30, 0.07)      # 35 cm length x 30 cm width (zero-topple footprint)
BODY_BOTTOM_Z = 0.025
BODY_TOP_Z = BODY_BOTTOM_Z + BODY_SIZE[2]          # 0.095 m
BODY_MASS = 5.45                                   # 4.45 kg robot + 1.0 kg book payload
ROBOT_DRY_MASS = 4.45
FOOTPRINT = 0.35
BUMPER = FOOTPRINT / 2                             # 0.175 m

WHEEL_DIAMETER = 0.080                             # 80 mm-A Mecanum Pack (SKU 1187482)
WHEEL_RADIUS = WHEEL_DIAMETER / 2                  # 0.040 m
WHEEL_SOURCE_DIAMETER = 0.100
WHEEL_X = 0.145                                    # 29 cm wheelbase (front/rear axle at +/-14.5 cm)
WHEEL_Y = 0.182                                    # 33 cm track width
WHEEL_FORCE = 2.94                                 # 30 kg.cm stall torque (Johnson 12V 300RPM, SKU 5728)
MECANUM_K = WHEEL_X + WHEEL_Y                      # 0.310 m
DRIVE_SIGNS = [1.0, 1.0, 1.0]
YOUBOT_MODEL = None
CAM_RES = (640, 480)                               # USB 2.0 720p UVC Webcam (/dev/video0)
CAM_FOV_DEG = 60.0

# --------------------------------------------------------------- Z-Lift + Puller + Gripper (New Mechanism)
Z_LIFT_MIN = 0.155                                 # Lowest carriage height (m)
Z_LIFT_MAX = 0.685                                 # Max height on 600mm T8 screw (0.530m usable stroke)
Z_LIFT_TRAVEL = 0.200                              # Low travel carry height (SF = 2.18 anti-topple)
Z_LIFT_RACK1 = 0.270                               # Rack 1 book grab center (16.5cm floor + 9cm)
Z_LIFT_RACK2 = 0.685                               # Rack 2 book grab center (59.7cm floor + 8.8cm)
Z_LIFT_TABLE = 0.360                               # Drop table height
Z_LIFT_MAX_VEL = 0.080                             # 80 mm/s (NEMA 17 + 8mm/rev 4-start T8)
Z_LIFT_ACCEL = 0.250                               # m/s^2 smooth stepper ramp
Z_LIFT_FORCE = 45.0                                # N (NEMA 17 4.4 kg.cm gives >14x margin on 1.5kg)

PULLER_X_ORIGIN = 0.140                            # Carriage front offset from base center (m)
PULLER_STROKE = 0.160                              # 16 cm horizontal push/pull tray (MG996R #1)
PULLER_MAX_VEL = 0.250                             # m/s
PULLER_FORCE = 35.0                                # N

GRIP_OPEN = 0.065                                  # travel per finger (m)
GRIP_FORCE = 35.0                                  # N (MG996R #2 parallel gripper)
GRIP_MIN_HOLD = 0.008
FINGER_LEN, FINGER_T, FINGER_H = 0.06, 0.012, 0.03

# --------------------------------------------------------------- Legacy 4-DOF Aliases (for old .ttt fallback)
TURRET_H = 0.054
Z_YAW = BODY_TOP_Z
Z_SHOULDER = Z_YAW + TURRET_H
ARM_L1 = 0.20
ARM_L2 = 0.18
ARM_L3 = 0.12
ARM_LIMITS = {
    'yaw': (-2.8, 2.8),
    'th1': (-0.6, 2.4),
    'th2': (-2.9, 0.4),
    'th3': (-2.2, 2.2)
}
ARM_JOINT_FORCE = 25.0
CARRY_TIP = (0.22, 0.00, 0.20)

# --------------------------------------------------------------- grasp tuning
GRASP_DEPTH = 0.035
GRASP_Z_OFFSET = 0.04
PRE_GRASP_OFFSET = 0.07
LIFT_HEIGHT = 0.03                                 # +3 cm lift clearance off shelf
RELEASE_GAP = 0.01
GRASP_MODE = 'rigid'

APPROACH_STANDOFF = 0.34
PICK_TABLE_STANDOFF = 0.32
RETURN_SHELF_PLACE_Z = 0.36

# --------------------------------------------------------------- drop table
TABLE_SIZE = (0.42, 0.72, 0.28)
TABLE_TOP_Z = 0.282
TABLE_STANDOFF = 0.32
TABLE_INSET = 0.15
TABLE_SLOTS = [0.12, 0.16, 0.20, 0.24]
TABLE_APPROACH_Y = 0.185

# --------------------------------------------------------------- base motion (Fast & Anti-Topple)
MAX_LIN_SPEED = 0.90                               # Real 3S LiPo + L298N speed (~0.90 m/s)
MAX_STRAFE_SPEED = 0.65
MAX_ROT_SPEED = 1.80
LIN_ACCEL = 1.80                                   # m/s^2 (safely below 3.5 m/s^2 tipping limit)
ROT_ACCEL = 2.50
POS_GAIN = 2.2
HEADING_GAIN = 2.5
POS_TOLERANCE = 0.03
YAW_TOLERANCE = 0.04
NAV_TIMEOUT = 60.0
WALL_MARGIN = 0.30

SIM_TIME_STEP = 0.01
SETTLE_STEPS = 60

# --------------------------------------------------------------- Arduino UNO Q 2GB Pinout (3.3V Logic!)
UNOQ_PINS = {
    'A4988_STEP': 2,     # D2
    'A4988_DIR': 3,      # D3
    'A4988_EN': 4,       # D4 (Active LOW holding torque for 4-start T8)
    'L298N_F_ENA': 5,    # D5 (Hardware PWM ~)
    'L298N_F_IN1': 7,    # D7
    'L298N_F_IN2': 8,    # D8
    'L298N_F_ENB': 6,    # D6 (Hardware PWM ~)
    'L298N_F_IN3': 11,   # D11
    'L298N_F_IN4': 12,   # D12
    'L298N_R_ENA': 9,    # D9 (Hardware PWM ~)
    'L298N_R_IN1': 13,   # D13
    'L298N_R_IN2': 'A2', # A2
    'L298N_R_ENB': 10,   # D10 (Hardware PWM ~)
    'L298N_R_IN3': 'A3', # A3
    'L298N_R_IN4': 'A4', # A4
    'SERVO_SLIDE': 'A5', # A5 (MG996R #1 horizontal puller)
    'SERVO_GRIP': 20,    # D20 (MG996R #2 parallel gripper; A0/A1 kept free!)
}

# --------------------------------------------------------------- services
BACKEND_URL = 'http://127.0.0.1:8000'
OLLAMA_URL = 'http://localhost:11434/api/generate'
OLLAMA_MODEL = 'llama3.2:3b'
OLLAMA_TIMEOUT = 30
ESP32_CAM_URL = 'http://192.168.1.15:81/stream'
UVC_CAM_INDEX = 0                                  # /dev/video0 on UNO Q 8-in-1 Hub
ROUTER_SOCK_PATH = '/var/run/arduino-router.sock'
SCAN_TIMEOUT = 60
SCAN_COOLDOWN = 1.5
FALLBACK_MEMBER_ID = 'S2500023'