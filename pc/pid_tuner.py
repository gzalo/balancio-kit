import asyncio
import struct
import math
import pygame
import sys
import threading
import queue
import time
from collections import deque
from bleak import BleakClient

# BLE config
#DEVICE_ADDRESS = "CC:7B:5C:A7:E9:AE"
DEVICE_ADDRESS = "C8:2E:18:52:04:6A"
CHAR_WRITE_UUID = "fedcba98-7654-3210-7654-fedcba987654"
CHAR_NOTIFY_UUID = "abcdefab-1234-5678-1234-abcdefabcdef"

# PID defaults
KP_PITCH = 700
KI_PITCH = 1000
KD_PITCH = 5.0

# Setpoint
PITCH_SETPOINT = -0.04  # degrees

# State
p_value = KP_PITCH
i_value = KI_PITCH
d_value = KD_PITCH
running = True

# Data storage for plotting
MAX_DATA_POINTS = 200  # Keep last 200 data points
pitch_data = deque(maxlen=MAX_DATA_POINTS)
motor_data = deque(maxlen=MAX_DATA_POINTS)
time_data = deque(maxlen=MAX_DATA_POINTS)
start_time = time.time()

# Current values
current_pitch = 0.0
current_motor = 0.0

# Key state tracking for continuous adjustment
keys_pressed = {
    pygame.K_UP: False,    # Increase P
    pygame.K_DOWN: False,  # Decrease P
    pygame.K_LEFT: False,  # Increase I
    pygame.K_RIGHT: False, # Decrease I
    pygame.K_q: False,     # Increase D
    pygame.K_e: False      # Decrease D
}

# Thread-safe queue for commands
command_queue = queue.Queue()

# BLE notification handler
def notification_handler(sender, data: bytearray):
    global current_pitch, current_motor, pitch_data, motor_data, time_data
    try:
        # Expect 8 bytes: 4 bytes for pitch (float) + 4 bytes for motor (float)
        if len(data) == 8:
            pitch = struct.unpack('<f', data[:4])[0]
            motor = struct.unpack('<f', data[4:])[0]
            
            current_pitch = pitch
            current_motor = motor
            
            # Add to plot data
            current_time = time.time() - start_time
            pitch_data.append(pitch)
            motor_data.append(motor)
            time_data.append(current_time)
            
            print(f"[Robot] Pitch: {pitch:.2f}°, Motor: {motor:.2f}")
        else:
            print(f"Unexpected data length: {len(data)} bytes")
    except Exception as e:
        print(f"Error parsing notification data: {e}")

def update_pid_values():
    """Update PID values based on currently pressed keys"""
    global p_value, i_value, d_value
    
    changed = False
    
    # Handle P value (UP/DOWN arrows)
    if keys_pressed[pygame.K_UP]:
        p_value += 100
        changed = True
    elif keys_pressed[pygame.K_DOWN]:
        p_value = max(0, p_value - 100)  # Don't go below 0
        changed = True
    
    # Handle I value (LEFT/RIGHT arrows)
    if keys_pressed[pygame.K_LEFT]:
        i_value += 1000
        changed = True
    elif keys_pressed[pygame.K_RIGHT]:
        i_value = max(0, i_value - 1000)  # Don't go below 0
        changed = True
    
    # Handle D value (Q/E keys)
    if keys_pressed[pygame.K_q]:
        d_value += 1.0
        changed = True
    elif keys_pressed[pygame.K_e]:
        d_value = max(0.0, d_value - 1.0)  # Don't go below 0
        changed = True
    
    # Send command to robot if values changed
    if changed:
        command_queue.put((p_value, i_value, d_value))

def draw_graph(surface, data, color, y_offset, scale, label, min_val=-50, max_val=50, setpoint=None):
    """Draw a line graph on the given surface"""
    if len(data) < 2:
        return
    
    font = pygame.font.Font(None, 24)
    
    # Graph dimensions
    graph_x = 10
    graph_y = y_offset
    graph_width = 460
    graph_height = 80
    
    # Draw graph border
    pygame.draw.rect(surface, (100, 100, 100), (graph_x, graph_y, graph_width, graph_height), 2)
    
    # Draw zero line
    zero_y = graph_y + graph_height // 2
    pygame.draw.line(surface, (80, 80, 80), (graph_x, zero_y), (graph_x + graph_width, zero_y), 1)
    
    # Draw setpoint line (if provided)
    if setpoint is not None and min_val <= setpoint <= max_val:
        setpoint_y = zero_y - int((setpoint / max(abs(min_val), abs(max_val))) * (graph_height // 2))
        pygame.draw.line(surface, (255, 50, 50), (graph_x, setpoint_y), (graph_x + graph_width, setpoint_y), 2)
        # Add setpoint label
        small_font = pygame.font.Font(None, 16)
        setpoint_text = small_font.render(f"SP: {setpoint:.3f}", True, (255, 50, 50))
        surface.blit(setpoint_text, (graph_x + graph_width + 5, setpoint_y - 8))
    
    # Scale data to fit graph
    points = []
    for i, value in enumerate(data):
        x = graph_x + (i * graph_width) // max(1, len(data) - 1)
        # Clamp value to range
        clamped_value = max(min_val, min(max_val, value))
        y = zero_y - int((clamped_value / max(abs(min_val), abs(max_val))) * (graph_height // 2))
        points.append((x, y))
    
    # Draw the line
    if len(points) > 1:
        pygame.draw.lines(surface, color, False, points, 2)
    
    # Draw label and current value
    error_text = ""
    if setpoint is not None and data:
        error = data[-1] - setpoint
        error_text = f" (err: {error:+.3f})"
    
    label_text = font.render(f"{label}: {data[-1]:.2f}{error_text}" if data else f"{label}: --", True, color)
    surface.blit(label_text, (graph_x, graph_y - 25))
    
    # Draw scale indicators
    small_font = pygame.font.Font(None, 16)
    max_text = small_font.render(f"{max_val}", True, (150, 150, 150))
    min_text = small_font.render(f"{min_val}", True, (150, 150, 150))
    zero_text = small_font.render("0", True, (150, 150, 150))
    
    surface.blit(max_text, (graph_x + graph_width + 5, graph_y))
    surface.blit(min_text, (graph_x + graph_width + 5, graph_y + graph_height - 15))
    surface.blit(zero_text, (graph_x + graph_width + 5, zero_y - 8))

async def ble_worker():
    """BLE worker running in separate thread"""
    global running
    
    try:
        async with BleakClient(DEVICE_ADDRESS) as client:
            print("Connected to ESP32")
            await client.start_notify(CHAR_NOTIFY_UUID, notification_handler)
            
            # Send initial PID values
            command_queue.put((p_value, i_value, d_value))
            
            while running:
                try:
                    # Check for commands (non-blocking)
                    try:
                        command = command_queue.get_nowait()
                        if command == "QUIT":
                            break
                        elif isinstance(command, tuple) and len(command) == 3:
                            p_val, i_val, d_val = command
                            # Pack as three floats: P, I, D
                            data = struct.pack("<fff", float(p_val), float(i_val), float(d_val))
                            await client.write_gatt_char(CHAR_WRITE_UUID, data)
                            print(f"[PC -> Robot] P={p_val}, I={i_val}, D={d_val}")
                    except queue.Empty:
                        pass
                    
                    # Small sleep to prevent busy waiting
                    await asyncio.sleep(0.001)
                    
                except Exception as e:
                    print(f"Error in BLE loop: {e}")
                    break
                    
            await client.stop_notify(CHAR_NOTIFY_UUID)
            print("BLE worker stopped")
            
    except Exception as e:
        print(f"BLE Connection Error: {e}")

def ble_thread_worker():
    """Entry point for BLE thread"""
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    try:
        loop.run_until_complete(ble_worker())
    finally:
        loop.close()

def main():
    global p_value, i_value, d_value, running, keys_pressed, current_pitch, current_motor
    
    # Start BLE thread
    ble_thread = threading.Thread(target=ble_thread_worker, daemon=True)
    ble_thread.start()
    
    # Pygame setup - larger window for graphs
    pygame.init()
    screen = pygame.display.set_mode((500, 600))
    pygame.display.set_caption("PID Tuning Control with Real-time Plot")
    clock = pygame.time.Clock()
    
    print("PID Tuning Control Started. ESC to quit.")
    print(f"Pitch setpoint: {PITCH_SETPOINT:.3f} degrees")
    print("Controls:")
    print("  UP/DOWN arrows: Increase/Decrease P by 100")
    print("  LEFT/RIGHT arrows: Increase/Decrease I by 1000") 
    print("  Q/E keys: Increase/Decrease D by 10")
    print("  R key: Reset to defaults")
    print("  C key: Clear graph data")
    
    # Timing for key repeat
    last_update = 0
    key_repeat_delay = 200  # milliseconds between updates when holding key
    
    # Main pygame loop (runs in main thread)
    while running:
        current_time = pygame.time.get_ticks()
        
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_r:
                    # Reset to defaults
                    p_value = KP_PITCH
                    i_value = KI_PITCH
                    d_value = KD_PITCH
                    command_queue.put((p_value, i_value, d_value))
                    print("Reset PID values to defaults")
                elif event.key == pygame.K_c:
                    # Clear graph data
                    pitch_data.clear()
                    motor_data.clear()
                    time_data.clear()
                    print("Cleared graph data")
                elif event.key in keys_pressed:
                    keys_pressed[event.key] = True
                    # Immediate update on key press
                    update_pid_values()
                    last_update = current_time
            elif event.type == pygame.KEYUP:
                if event.key in keys_pressed:
                    keys_pressed[event.key] = False
        
        # Handle continuous key press updates
        if any(keys_pressed.values()) and current_time - last_update >= key_repeat_delay:
            update_pid_values()
            last_update = current_time
        
        # Draw background
        screen.fill((30, 30, 30))  # Dark background
        
        # Display current PID values
        font = pygame.font.Font(None, 36)
        medium_font = pygame.font.Font(None, 28)
        small_font = pygame.font.Font(None, 24)
        
        # PID values
        p_text = font.render(f"P: {p_value}", True, (255, 255, 255))
        i_text = font.render(f"I: {i_value}", True, (255, 255, 255))
        d_text = font.render(f"D: {d_value:.1f}", True, (255, 255, 255))
        
        # Current sensor values with error calculation
        pitch_error = current_pitch - PITCH_SETPOINT
        pitch_text = medium_font.render(f"Current Pitch: {current_pitch:.2f}° (err: {pitch_error:+.3f}°)", True, (100, 255, 100))
        motor_text = medium_font.render(f"Current Motor: {current_motor:.2f}", True, (100, 150, 255))
        
        # Show which keys are pressed
        key_states = []
        if keys_pressed[pygame.K_UP]: key_states.append("UP(P+)")
        if keys_pressed[pygame.K_DOWN]: key_states.append("DOWN(P-)")
        if keys_pressed[pygame.K_LEFT]: key_states.append("LEFT(I+)")
        if keys_pressed[pygame.K_RIGHT]: key_states.append("RIGHT(I-)")
        if keys_pressed[pygame.K_q]: key_states.append("Q(D+)")
        if keys_pressed[pygame.K_e]: key_states.append("E(D-)")
        
        keys_text = small_font.render(f"Active: {', '.join(key_states) if key_states else 'None'}", True, (200, 200, 200))
        
        # Control instructions
        inst_text1 = small_font.render("UP/DOWN: P±100  LEFT/RIGHT: I±1000  Q/E: D±10", True, (180, 180, 180))
        inst_text2 = small_font.render("R: Reset  C: Clear graphs  ESC: Quit", True, (180, 180, 180))
        
        # Blit text
        screen.blit(p_text, (20, 20))
        screen.blit(i_text, (150, 20))
        screen.blit(d_text, (280, 20))
        screen.blit(pitch_text, (20, 60))
        screen.blit(motor_text, (20, 90))
        screen.blit(keys_text, (20, 120))
        screen.blit(inst_text1, (20, 145))
        screen.blit(inst_text2, (20, 165))
        
        # Draw graphs
        # Pitch graph (green) with setpoint line - range -0.6 to 0.6 degrees
        draw_graph(screen, pitch_data, (100, 255, 100), 200, 1.0, "Pitch (degrees)", -0.6, 0.6, setpoint=PITCH_SETPOINT)
        
        # Motor PWM graph (blue) - range -255 to 255 (typical PWM range)
        draw_graph(screen, motor_data, (100, 150, 255), 320, 1.0, "Motor PWM", -255, 255)
        
        # Data points counter
        data_text = small_font.render(f"Data points: {len(pitch_data)}/{MAX_DATA_POINTS}", True, (150, 150, 150))
        screen.blit(data_text, (20, 570))
        
        pygame.display.flip()
        clock.tick(30)  # 30 FPS for smooth plotting
    
    # Cleanup
    print("Shutting down...")
    command_queue.put("QUIT")
    
    # Wait for BLE thread to finish
    if ble_thread.is_alive():
        ble_thread.join(timeout=3.0)
    
    pygame.quit()
    print("Shutdown complete.")

if __name__ == "__main__":
    main()