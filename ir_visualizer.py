import serial
import pygame
import sys

COM_PORT = "COM10"  # Change to your ESP32-S3 COM port
BAUD_RATE = 115200

# PixArt native sensor resolution
SENSOR_W = 1024
SENSOR_H = 768

# Distinct colors for the 4 tracked IR blobs
COLORS = [
    (255, 60, 60),    # Dot 1: Red
    (60, 255, 60),    # Dot 2: Green
    (60, 160, 255),   # Dot 3: Blue
    (255, 220, 60),   # Dot 4: Yellow
]

ser = serial.Serial(COM_PORT, BAUD_RATE, timeout=0.05)

pygame.init()
screen = pygame.display.set_mode((SENSOR_W, SENSOR_H))
pygame.display.set_caption("PixArt Wii IR Camera - 4-Point Visualizer")
font = pygame.font.SysFont("Consolas", 18)
clock = pygame.time.Clock()

dots = [(1023, 1023, 0)] * 4

while True:
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            ser.close()
            pygame.quit()
            sys.exit()

    # Read latest serial lines without lag
    while ser.in_waiting:
        try:
            line = ser.readline().decode("utf-8", errors="ignore").strip()
            print(line)  # Optional: print raw serial data for debugging
            if line.startswith("IR,"):
                parts = list(map(int, line.split(",")[1:]))
                if len(parts) == 12:
                    dots = [
                        (parts[0], parts[1], parts[2]),
                        (parts[3], parts[4], parts[5]),
                        (parts[6], parts[7], parts[8]),
                        (parts[9], parts[10], parts[11]),
                    ]
        except ValueError:
            pass

    # Draw dark background & center crosshair
    screen.fill((18, 18, 24))
    pygame.draw.line(screen, (45, 45, 55), (SENSOR_W // 2, 0), (SENSOR_W // 2, SENSOR_H), 1)
    pygame.draw.line(screen, (45, 45, 55), (0, SENSOR_H // 2), (SENSOR_W, SENSOR_H // 2), 1)

    # Draw all valid IR dots
    for idx, (x, y, size) in enumerate(dots):
        if x < 1023 and y < 768:
            # Mirror X if you want webcam-style movement: draw_x = SENSOR_W - x
            draw_x, draw_y = x, y
            radius = max(8, size * 3)
            pygame.draw.circle(screen, COLORS[idx], (draw_x, draw_y), radius)
            pygame.draw.circle(screen, (255, 255, 255), (draw_x, draw_y), radius, 2)

            label = font.render(f"D{idx+1} ({x},{y}) S:{size}", True, COLORS[idx])
            screen.blit(label, (draw_x + radius + 6, draw_y - 10))

    pygame.display.flip()
    clock.tick(60)
