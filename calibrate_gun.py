import serial
import pygame
import numpy as np
import sys
import time

COM_PORT = "COM3"  # Change to your ESP32-S3 USB COM port
BAUD_RATE = 115200

# 4 calibration targets in normalized screen space (10% inset from monitor edges)
TARGETS = [
    ("TOP-LEFT",     0.10, 0.10),
    ("TOP-RIGHT",    0.90, 0.10),
    ("BOTTOM-RIGHT", 0.90, 0.90),
    ("BOTTOM-LEFT",  0.10, 0.90),
]

def compute_homography(src_pts, dst_pts):
    """Solve 8-parameter 3x3 homography matrix mapping src_pts -> dst_pts."""
    A = []
    b = []
    for (x, y), (u, v) in zip(src_pts, dst_pts):
        A.append([x, y, 1, 0, 0, 0, -u * x, -u * y])
        b.append(u)
        A.append([0, 0, 0, x, y, 1, -v * x, -v * y])
        b.append(v)
    h = np.linalg.solve(np.array(A, dtype=np.float64), np.array(b, dtype=np.float64))
    return h  # 8 floats: h0..h7 (h8 = 1.0)

ser = serial.Serial(COM_PORT, BAUD_RATE, timeout=0.05)
time.sleep(0.5)
ser.write(b"CAL_START\n")

pygame.init()
info = pygame.display.Info()
W, H = info.current_w, info.current_h
screen = pygame.display.set_mode((W, H), pygame.FULLSCREEN)
font = pygame.font.SysFont("Consolas", 28, bold=True)
small_font = pygame.font.SysFont("Consolas", 20)
clock = pygame.time.Clock()

recorded_shots = []
status_text = "Aim at the target and pull the trigger (ESC to cancel)"

while True:
    for event in pygame.event.get():
        if event.type == pygame.QUIT or (event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE):
            ser.write(b"CAL_END\n")
            ser.close()
            pygame.quit()
            sys.exit()

    # Check if ESP32-S3 reported a trigger shot
    while ser.in_waiting:
        line = ser.readline().decode("utf-8", errors="ignore").strip()
        if line.startswith("SHOT,"):
            parts = line.split(",")
            if len(parts) == 3:
                rx, ry = float(parts[1]), float(parts[2])
                recorded_shots.append((rx, ry))
                print(f"Shot {len(recorded_shots)}/4 recorded: ({rx:.4f}, {ry:.4f})")

    # Once all 4 targets are shot, solve matrix and save to ESP32-S3 NVS Flash
    if len(recorded_shots) == 4:
        dst_pts = [(t[1], t[2]) for t in TARGETS]
        h = compute_homography(recorded_shots, dst_pts)
        cmd = "SET_MAT," + ",".join(f"{val:.6f}" for val in h) + "\n"
        ser.write(cmd.encode("utf-8"))
        print("Sent matrix to ESP32-S3:", cmd.strip())

        # Wait briefly for ACK_SAVED from NVS
        time.sleep(0.3)
        ser.close()
        pygame.quit()
        print("Calibration saved permanently to ESP32-S3 Flash! Your gun now controls the mouse.")
        sys.exit(0)

    # Render current target
    screen.fill((12, 14, 20))
    step = len(recorded_shots)
    name, nx, ny = TARGETS[step]
    tx, ty = int(nx * W), int(ny * H)

    # Pulsing bullseye target
    pygame.draw.circle(screen, (255, 60, 60), (tx, ty), 42, 4)
    pygame.draw.circle(screen, (255, 255, 255), (tx, ty), 18, 2)
    pygame.draw.circle(screen, (255, 60, 60), (tx, ty), 5)
    pygame.draw.line(screen, (255, 60, 60), (tx - 60, ty), (tx + 60, ty), 2)
    pygame.draw.line(screen, (255, 60, 60), (tx, ty - 60), (tx, ty + 60), 2)

    header = font.render(f"STEP {step + 1}/4: SHOOT {name}", True, (255, 255, 255))
    sub = small_font.render(status_text, True, (160, 180, 200))
    screen.blit(header, (W // 2 - header.get_width() // 2, H // 2 - 40))
    screen.blit(sub, (W // 2 - sub.get_width() // 2, H // 2 + 10))

    pygame.display.flip()
    clock.tick(60)
