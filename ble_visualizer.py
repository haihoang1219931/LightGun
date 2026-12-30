import asyncio
import math
import struct
import threading
import pygame
import sys
from bleak import BleakScanner, BleakClient

DEVICE_NAME = "C3-Gun"
TELEM_CHAR_UUID = "0000fff1-0000-1000-8000-00805f9b34fb"

SENSOR_W = 1024
SENSOR_H = 768

COLORS = [
    (255, 70, 70),     # Dot 1: Red
    (70, 255, 110),    # Dot 2: Green
    (70, 170, 255),    # Dot 3: Blue
    (255, 220, 70),    # Dot 4: Yellow
]

BTN_NAMES = ["FIRE", "RELOAD", "UP", "RIGHT", "DOWN", "LEFT", "ACCEPT", "BACK"]
CORNER_NAMES = ["TL", "TR", "BR", "BL"]

# Shared state updated by the background BLE thread
state = {
    "connected": False,
    "status_msg": f"Scanning for '{DEVICE_NAME}'...",
    "mode": "PLAY",
    "buttons": [],
    "corners_done": [False, False, False, False],
    "tracking_ok": False,
    "dots": [(1023, 1023)] * 4,
}
state_lock = threading.Lock()


def parse_telemetry(sender, data: bytearray):
    if len(data) != 20:
        return
    unpacked = struct.unpack("<BBBB8H", data)
    mode = "CALIB" if unpacked[0] == 1 else "PLAY"
    btn_mask = unpacked[1]
    status = unpacked[2]

    pressed = [name for idx, name in enumerate(BTN_NAMES) if (btn_mask & (1 << idx))]
    corners = [bool(status & (1 << c)) for c in range(4)]
    tracking_ok = bool(status & (1 << 4))
    dots = [(unpacked[4 + i], unpacked[8 + i]) for i in range(4)]

    with state_lock:
        state["mode"] = mode
        state["buttons"] = pressed
        state["corners_done"] = corners
        state["tracking_ok"] = tracking_ok
        state["dots"] = dots


async def ble_worker():
    while True:
        with state_lock:
            state["connected"] = False
            state["status_msg"] = f"Scanning for '{DEVICE_NAME}'..."

        # 1. Standard BLE scan (works immediately when C3-Gun is not locked by Windows HID)
        target_dev = await BleakScanner.find_device_by_name(DEVICE_NAME, timeout=4.0)

        # 2. Fallback: WinRT lookup (handles string or int bluetooth_address safely)
        if not target_dev:
            try:
                from winrt.windows.devices.enumeration import DeviceInformation
                from winrt.windows.devices.bluetooth import BluetoothLEDevice

                selector = BluetoothLEDevice.get_device_selector()
                dev_infos = await DeviceInformation.find_all_async(selector)
                for info in dev_infos:
                    if info.name and DEVICE_NAME.lower() in info.name.lower():
                        ble_dev = await BluetoothLEDevice.from_id_async(info.id)
                        if ble_dev:
                            addr = ble_dev.bluetooth_address
                            if isinstance(addr, int):
                                addr = ":".join(f"{(addr >> (8 * i)) & 0xFF:02X}" for i in reversed(range(6)))
                            target_dev = addr
                            break
            except Exception as e:
                print("WinRT lookup note:", e)

        if not target_dev:
            await asyncio.sleep(1.0)
            continue

        with state_lock:
            state["status_msg"] = f"Connecting to {DEVICE_NAME}..."

        try:
            async with BleakClient(target_dev, timeout=10.0) as client:
                with state_lock:
                    state["connected"] = True
                    state["status_msg"] = f"Connected: {DEVICE_NAME}"

                while client.is_connected:
                    raw_bytes = await client.read_gatt_char(TELEM_CHAR_UUID)
                    parse_telemetry(None, raw_bytes)
                    await asyncio.sleep(0.03)  # ~33 FPS wireless telemetry
        except Exception as e:
            print("BLE connection error:", e)
            with state_lock:
                state["status_msg"] = f"Retrying BLE... ({type(e).__name__})"
            await asyncio.sleep(1.5)

def start_ble_thread():
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    loop.run_until_complete(ble_worker())


def sort_quadrilateral(pts):
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    return sorted(pts, key=lambda p: math.atan2(p[1] - cy, p[0] - cx))


def main():
    ble_thread = threading.Thread(target=start_ble_thread, daemon=True)
    ble_thread.start()

    pygame.init()
    screen = pygame.display.set_mode((SENSOR_W, SENSOR_H))
    pygame.display.set_caption("C3-Gun Wireless BLE LightGun Visualizer")
    font = pygame.font.SysFont("Consolas", 17)
    hud_font = pygame.font.SysFont("Consolas", 16, bold=True)
    clock = pygame.time.Clock()

    while True:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit()
                sys.exit()

        with state_lock:
            connected = state["connected"]
            status_msg = state["status_msg"]
            mode = state["mode"]
            buttons = list(state["buttons"])
            corners_done = list(state["corners_done"])
            tracking_ok = state["tracking_ok"]
            dots = list(state["dots"])

        # Background & subtle grid
        screen.fill((16, 18, 24))
        for gx in range(128, SENSOR_W, 128):
            pygame.draw.line(screen, (28, 32, 42), (gx, 0), (gx, SENSOR_H), 1)
        for gy in range(128, SENSOR_H, 128):
            pygame.draw.line(screen, (28, 32, 42), (0, gy), (SENSOR_W, gy), 1)

        # Camera center crosshair (512, 384)
        cx, cy = SENSOR_W // 2, SENSOR_H // 2
        pygame.draw.circle(screen, (0, 230, 180), (cx, cy), 18, 2)
        pygame.draw.line(screen, (0, 230, 180), (cx - 28, cy), (cx + 28, cy), 2)
        pygame.draw.line(screen, (0, 230, 180), (cx, cy - 28), (cx, cy + 28), 2)

        # Draw valid IR dots
        active_pts = []
        for idx, (x, y) in enumerate(dots):
            if x < 1023 and y < 768:
                # raw.x is already mirrored on ESP32; flip Y so top-to-bottom matches screen
                draw_x = (SENSOR_W - 1) - x
                draw_y = (SENSOR_H - 1) - y
                active_pts.append((draw_x, draw_y))

                pygame.draw.circle(screen, COLORS[idx], (draw_x, draw_y), 12)
                pygame.draw.circle(screen, (255, 255, 255), (draw_x, draw_y), 12, 2)
                lbl = font.render(f"D{idx+1} ({draw_x},{draw_y})", True, COLORS[idx])
                screen.blit(lbl, (min(draw_x + 16, SENSOR_W - 165), max(draw_y - 10, 48)))

        # Connect 3 or 4 dots with quadrilateral polygon
        if len(active_pts) >= 3:
            ordered = sort_quadrilateral(active_pts)
            pygame.draw.polygon(screen, (0, 220, 180), ordered, 2)

        # --- Top HUD Bar ---
        pygame.draw.rect(screen, (26, 30, 40), (0, 0, SENSOR_W, 42))
        pygame.draw.line(screen, (50, 58, 75), (0, 42), (SENSOR_W, 42), 1)

        # Mode Badge
        mode_color = (255, 165, 40) if mode == "CALIB" else (60, 230, 120)
        mode_surf = hud_font.render(f"MODE: {mode}", True, mode_color)
        screen.blit(mode_surf, (14, 12))

        # Tracking Lock Status
        lock_color = (60, 230, 120) if tracking_ok else (255, 80, 80)
        lock_surf = hud_font.render(f"LOCK: {'OK' if tracking_ok else 'NO'} ({len(active_pts)}/4)", True, lock_color)
        screen.blit(lock_surf, (145, 12))

        # Calibrated Corners Indicators (TL, TR, BR, BL)
        x_cursor = 300
        for c_idx, c_name in enumerate(CORNER_NAMES):
            c_col = (60, 230, 120) if corners_done[c_idx] else (90, 95, 110)
            c_surf = hud_font.render(f"[{c_name}]", True, c_col)
            screen.blit(c_surf, (x_cursor, 12))
            x_cursor += 46

        # Pressed Buttons & Connection Status
        btn_str = "+".join(buttons) if buttons else "None"
        right_text = f"BTNS: {btn_str}  |  {status_msg}" if connected else status_msg
        right_surf = hud_font.render(right_text, True, (210, 220, 235))
        screen.blit(right_surf, (500, 12))

        pygame.display.flip()
        clock.tick(60)


if __name__ == "__main__":
    main()
