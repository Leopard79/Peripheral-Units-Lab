from pathlib import Path

# ==============================================================================
# Project Paths (Resolved relative to main/)
# ==============================================================================
MAIN_DIR = Path(__file__).resolve().parent.parent
MODEL_PATH = r"C:\Users\Rami\Desktop\YOLO\runs\detect\FalconEye_Models\drone_v7\weights\best.pt"
VOICE_MODEL_DIR = MAIN_DIR / "model_en"
VOICE_CACHE_DIR = MAIN_DIR / "voice_cache"
LOG_DIR = MAIN_DIR / "test_logs"

# ==============================================================================
# ESP32 Serial Settings (Unified Protocol: T=Tracking, S=Stabilizer, C=Comms)
# ==============================================================================
ENABLE_SERIAL = True
SERIAL_PORT = "COM10"        # Update if your ESP32 uses another COM port
BAUD_RATE = 115200
SERIAL_BOOT_WAIT_S = 2.0
SERIAL_READ_TIMEOUT_S = 0.05

# ==============================================================================
# Camera Settings (640x480 @ 30 FPS, Manual Exposure, Duplicate Filter)
# ==============================================================================
CAMERA_INDEX = 1             # 0 = built-in webcam, 1 = USB helmet camera
IMG_W = 640
IMG_H = 480
TARGET_FPS = 30
USE_DSHOW = True             # True on Windows for real manual exposure control
MANUAL_EXPOSURE = True
EXPOSURE_VAL = -6            # More negative = faster shutter & higher FPS
DUP_FRAME_DIFF_THRESH = 0.5  # Mean abs pixel diff below this = duplicate frame
MAX_DUP_RETRIES = 4          # Max quick retries to fetch a fresh frame
# ==============================================================================
# Auto Exposure & Adaptive Sky/Low-Light Enhancer
# ==============================================================================
ENABLE_AUTO_EXPOSURE = True
AE_EXP_BRIGHT = -4           # Brightest safe exposure to preserve 25-30 FPS
AE_EXP_DARK = -12            # Darkest exposure for bright sky
AE_START_EXP = -5
AE_TARGET_MEAN = 110
AE_USE_GAIN = False

ENABLE_ADAPTIVE_ENHANCER = True
ENH_SKY_ON_EXP = -7          # Activate SKY mode (CLAHE + sharpen) at/below this
ENH_SKY_OFF_EXP = -5         # Deactivate SKY mode (hysteresis) at/above this
# ==============================================================================
# Mechanical Limits & Directions (Validated in Phase 1)
# Tilt physical convention on platform: Negative (-) = UP, Positive (+) = DOWN
# ==============================================================================
PAN_LIMIT_DEG = 170.0        # Safe wire-protection limit (+/-170 deg)
TILT_MIN_DEG = -80.0         # Upward limit
TILT_MAX_DEG = 80.0          # Downward limit

PAN_MAX_SPEED_DEG_S = 80.0   # 80% safe speed limit
PAN_MAX_ACCEL_DEG_S2 = 120.0 # 80% safe acceleration limit
PAN_DEFAULT_POS_SPD = 55.0   # Default speed for POS/Scan moves
TILT_MAX_SPEED_DEG_S = 80.0

# Visual error -> Motor direction signs (verified in closed-loop tests)
PAN_DIR = 1
TILT_DIR = 1

# ==============================================================================
# Validated System Identification Constants (Used by Phase 3 Tracking Math)
# ==============================================================================
K_X = 18.73                  # Pan optical gain (px/deg)
K_Y = 16.65                  # Tilt optical gain (px/deg)
CAMERA_DELAY_PAN = 0.125     # Total Pan loop dead time (s)
CAMERA_DELAY_TILT = 0.111    # Total Tilt loop dead time (s)
R_PAN = 0.68                 # Pan measurement noise variance (px^2)
R_TILT = 0.35                # Tilt measurement noise variance (px^2)

# ==============================================================================
# Detection & Manual Joystick Defaults (Modes A, B, C)
# ==============================================================================
YOLO_CONF_THRESH = 0.7
JOY_MAX_PAN_DEG_S = 50.0     # Max manual pan speed from web joystick
JOY_TILT_STEP_DEG_S = 35.0   # Max manual tilt rate from web joystick

# ==============================================================================
# Mode A — Tracking Math (Kalman + PD + Feedforward + 4 CSV Improvements)
# ==============================================================================
# Fast Kalman tuning (~4-frame velocity response instead of ~12 frames)
Q_POS_PAN = 1.0
Q_VEL_PAN = 80.0
Q_POS_TILT = 1.0
Q_VEL_TILT = 60.0
LEAD_TIME = 0.0                # Zeroed to avoid double compensation with FF
EDGE_MARGIN_PX = 6             # Box touching image border -> inflate R
EDGE_R_MULT = 12.0             # Measurement variance multiplier near edges

# PD + Filtered Derivative + Feedforward (Simulink validated + raised FF caps)
PAN_KP = 0.22064
PAN_KD = 0.013795
PAN_N = 6.8303
PAN_K_FF = 0.80
PAN_FF_MAX_DEG_S = 65.0

TILT_KP = 0.2054
TILT_KD = 0.0076601
TILT_N = 4.2084
TILT_K_FF = 0.80
TILT_FF_MAX_DEG_S = 60.0

# Velocity LPF, Soft Deadzone & Anti-Overshoot FF Gate
VEL_LPF_ALPHA = 0.55           # Fast LPF for snappy reversals
VEL_SOFT_DZ_DEG_S = 1.5        # Suppresses tiny static FF jitter
FF_OPPOSE_ERR_PX = 12.0        # Cut FF immediately when fighting P above this error

# Hysteresis Deadzone (Zero jitter at center; Tilt wider for 1.2 deg MG90S backlash)
PAN_DZ_ENTER_DEG = 0.30
PAN_DZ_EXIT_DEG = 0.65
TILT_DZ_ENTER_DEG = 0.45
TILT_DZ_EXIT_DEG = 0.95

# Dual Confidence & Spatial Gating
MODE_A_CONF_ACQUIRE = 0.7     # Strict threshold during SCAN / CONFIRM
MODE_A_CONF_TRACK = 0.4       # Relaxed inside Kalman gate during motion blur
MODE_A_GATE_MIN_PX = 120.0
MODE_A_GATE_DIAG_MULT = 1.5

# ==============================================================================
# Mode A — State Machine, 2-Layer Step-and-Stare Scan & Alerts
# ==============================================================================
CONFIRM_WINDOW_FRAMES = 5      # 3-of-5 anti-false-positive filter
CONFIRM_MIN_HITS = 3
CONFIRM_TIMEOUT_S = 0.35

COAST_MAX_TIME_S = 0.80        # Stage 1 recovery: damped coasting
COAST_VEL_DECAY = 0.80         # Per 33ms frame velocity damping during coast
LOCAL_SEARCH_SPAN_DEG = 15.0   # Stage 2 recovery: +/-15 deg narrow sweep
LOCAL_SEARCH_TIME_S = 2.0
LOCAL_SEARCH_SPEED_DEG_S = 60.0

# 2-Layer Step-and-Stare Zigzag Scan (HFOV=34.2 deg, VFOV=25.6 deg)
SCAN_PAN_MIN_DEG = -165.0
SCAN_PAN_MAX_DEG = 165.0
SCAN_PAN_STEP_DEG = 30.0       # 4.2 deg horizontal overlap per stop
SCAN_DWELL_S = 1.2             # Static inspection pause per stop (s)
SCAN_PAN_SPEED_DEG_S = 55.0
SCAN_TILT_LAYERS_DEG = (-15.0, -37.0)  # Negative = UP (Layer 0 low sky, Layer 1 high sky)
SECTOR_HALF_WIDTH_DEG = 60.0   # Joystick sector scan half-width (+/-60 deg)

# Alert Anti-Spam Cooldown
ALERT_COOLDOWN_S = 4.0
ALERT_CLOCK_CHANGE_MIN = 1     # Break cooldown if clock direction changes >= 1 hour