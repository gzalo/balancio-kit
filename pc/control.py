import asyncio
import struct
import math
import pygame
import sys
import threading
import queue
import time
from bleak import BleakClient

# BLE config for two robots
ROBOT1_ADDRESS = "08:A6:F7:24:D3:9E"
ROBOT2_ADDRESS = "C8:2E:18:52:04:6A"
CHAR_WRITE_UUID = "fedcba98-7654-3210-7654-fedcba987654"
CHAR_NOTIFY_UUID = "abcdefab-1234-5678-1234-abcdefabcdef"

# Rate limiting constants
MAX_COMMANDS_PER_SECOND = 8
COMMAND_INTERVAL = 1.0 / MAX_COMMANDS_PER_SECOND  # 0.125 seconds between commands

# Color palette - Modern dark theme with neon accents
COLORS = {
    'bg_primary': (15, 15, 25),  # Very dark blue-black
    'bg_secondary': (25, 25, 40),  # Slightly lighter dark
    'accent_1': (0, 255, 150),  # Neon green
    'accent_2': (255, 80, 150),  # Neon pink
    'accent_3': (80, 150, 255),  # Neon blue
    'text_primary': (255, 255, 255),  # White
    'text_secondary': (200, 200, 220),  # Light gray
    'text_accent': (150, 255, 200),  # Light green
    'warning': (255, 100, 100),  # Red
    'success': (100, 255, 150),  # Green
    'neutral': (150, 150, 180),  # Gray
    'gold': (255, 215, 0),  # Gold for winner
}

# Robot states
robot1_state = {
    'pitch': 0.0,
    'yaw': 0.0,
    'fallen': False,
    'score': 0,
    'connected': False,
    'last_command_time': 0.0  # Track last command time for rate limiting
}

robot2_state = {
    'pitch': 0.0,
    'yaw': 0.0,
    'fallen': False,
    'score': 0,
    'connected': False,
    'last_command_time': 0.0  # Track last command time for rate limiting
}

running = True
game_won = False
winner = ""

# Joystick variables
joystick = None
joystick_connected = False

# Key state tracking for both robots
robot1_keys = {
    pygame.K_UP: False,
    pygame.K_DOWN: False,
    pygame.K_LEFT: False,
    pygame.K_RIGHT: False
}

robot2_keys = {
    pygame.K_w: False,
    pygame.K_s: False,
    pygame.K_a: False,
    pygame.K_d: False
}

# Joystick state tracking for robot2 (hat directions)
robot2_joystick = {
    'up': False,
    'down': False,
    'left': False,
    'right': False
}

# Thread-safe queues for commands
robot1_queue = queue.Queue()
robot2_queue = queue.Queue()

# Animation variables
frame_count = 0
connection_pulse = 0
score_bounce = [0, 0]  # Bounce animation for score changes

# BLE notification handlers
def robot1_notification_handler(sender, data: bytearray):
    global robot1_state, robot2_state, game_won, winner, score_bounce
    try:
        msg = data.decode("utf-8").strip()
        if msg.startswith("F") and len(msg) > 1:
            old_fallen = robot1_state['fallen']
            robot1_state['fallen'] = (msg[1] == "1")
            print(f"[Robot 1] Fallen status: {robot1_state['fallen']}")
            
            if not old_fallen and robot1_state['fallen'] and not game_won:
                robot2_state['score'] += 1
                score_bounce[1] = 20  # Trigger bounce animation for robot 2
                print(f"[Score] Robot 2: {robot2_state['score']}, Robot 1: {robot1_state['score']}")
                
                if robot2_state['score'] >= 5:
                    game_won = True
                    winner = "Robot 2 (Joystick/WASD)"
    except UnicodeDecodeError:
        pass

def robot2_notification_handler(sender, data: bytearray):
    global robot1_state, robot2_state, game_won, winner, score_bounce
    try:
        msg = data.decode("utf-8").strip()
        if msg.startswith("F") and len(msg) > 1:
            old_fallen = robot2_state['fallen']
            robot2_state['fallen'] = (msg[1] == "1")
            print(f"[Robot 2] Fallen status: {robot2_state['fallen']}")
            
            if not old_fallen and robot2_state['fallen'] and not game_won:
                robot1_state['score'] += 1
                score_bounce[0] = 20  # Trigger bounce animation for robot 1
                print(f"[Score] Robot 1: {robot1_state['score']}, Robot 2: {robot2_state['score']}")
                
                if robot1_state['score'] >= 5:
                    game_won = True
                    winner = "Robot 1 (Flechas)"
    except UnicodeDecodeError:
        pass

def can_send_command(robot_state):
    """Check if enough time has passed since last command to respect rate limit"""
    current_time = time.time()
    return (current_time - robot_state['last_command_time']) >= COMMAND_INTERVAL

def update_last_command_time(robot_state):
    """Update the last command time for rate limiting"""
    robot_state['last_command_time'] = time.time()

def clamp(val, min_val, max_val):
    return max(min_val, min(max_val, val))

def wrap_angle(angle):
    return angle % 360

def init_joystick():
    """Initialize joystick if available"""
    global joystick, joystick_connected
    
    pygame.joystick.init()
    joystick_count = pygame.joystick.get_count()
    
    if joystick_count > 0:
        joystick = pygame.joystick.Joystick(0)
        joystick.init()
        joystick_connected = True
        print(f"Joystick connected: {joystick.get_name()}")
        print(f"Number of hats: {joystick.get_numhats()}")
        print(f"Number of buttons: {joystick.get_numbuttons()}")
    else:
        joystick_connected = False
        print("No joystick detected")

def update_joystick_state():
    """Update joystick state for robot2"""
    global robot2_joystick
    
    if not joystick_connected or not joystick:
        return
    
    # Reset joystick state
    robot2_joystick = {
        'up': False,
        'down': False,
        'left': False,
        'right': False
    }
    
    # Check hat (D-pad) state
    if joystick.get_numaxes() > 2:
        axes = joystick.get_axis(0), joystick.get_axis(1)
        if axes[0] < -0.5:  # Left
            robot2_joystick['left'] = True
        elif axes[0] > 0.5:  # Right
            robot2_joystick['right'] = True
        if axes[1] < -0.5:  # Up
            robot2_joystick['up'] = True
        elif axes[1] > 0.5:  # Down
            robot2_joystick['down'] = True

def draw_rounded_rect(surface, color, rect, radius):
    """Draw a rounded rectangle"""
    x, y, w, h = rect
    pygame.draw.rect(surface, color, (x + radius, y, w - 2*radius, h))
    pygame.draw.rect(surface, color, (x, y + radius, w, h - 2*radius))
    pygame.draw.circle(surface, color, (x + radius, y + radius), radius)
    pygame.draw.circle(surface, color, (x + w - radius, y + radius), radius)
    pygame.draw.circle(surface, color, (x + radius, y + h - radius), radius)
    pygame.draw.circle(surface, color, (x + w - radius, y + h - radius), radius)

def draw_glow_rect(surface, color, rect, radius, glow_size=5):
    """Draw a glowing rounded rectangle"""
    x, y, w, h = rect
    
    # Draw multiple layers for glow effect
    for i in range(glow_size, 0, -1):
        alpha = max(10, 50 - i * 8)
        glow_color = (*color[:3], alpha)
        glow_surface = pygame.Surface((w + i*4, h + i*4), pygame.SRCALPHA)
        draw_rounded_rect(glow_surface, glow_color, (i*2, i*2, w, h), radius)
        surface.blit(glow_surface, (x - i*2, y - i*2))
    
    # Draw main rectangle
    draw_rounded_rect(surface, color, rect, radius)

def draw_gradient_rect(surface, color1, color2, rect):
    """Draw a vertical gradient rectangle"""
    x, y, w, h = rect
    for i in range(h):
        ratio = i / h
        r = int(color1[0] * (1 - ratio) + color2[0] * ratio)
        g = int(color1[1] * (1 - ratio) + color2[1] * ratio)
        b = int(color1[2] * (1 - ratio) + color2[2] * ratio)
        pygame.draw.line(surface, (r, g, b), (x, y + i), (x + w, y + i))

def draw_robot_visualizer(surface, x, y, w, h, robot_state, color, keys_pressed, is_robot1=True):
    """Draw a fancy robot status visualizer"""
    global frame_count, connection_pulse
    
    # Background with gradient
    bg_color1 = COLORS['bg_secondary']
    bg_color2 = (bg_color1[0] + 10, bg_color1[1] + 10, bg_color1[2] + 15)
    draw_gradient_rect(surface, bg_color1, bg_color2, (x, y, w, h))
    
    # Border color based on status
    if robot_state['fallen']:
        border_color = COLORS['warning']
    elif robot_state['connected']:
        # Pulsing connected indicator
        pulse = (math.sin(connection_pulse) + 1) / 2
        border_color = tuple(int(COLORS['success'][i] * (0.7 + 0.3 * pulse)) for i in range(3))
    else:
        border_color = COLORS['neutral']
    
    # Draw glowing border
    draw_glow_rect(surface, border_color, (x, y, w, h), 15, 3)
    
def draw_score_display(surface, score, x, y, bounce_amount):
    """Draw animated score with bounce effect"""
    global frame_count
    
    # Score bounce animation
    if bounce_amount > 0:
        score_bounce[0 if x < 400 else 1] -= 1
        scale_factor = 1 + (bounce_amount / 20) * 0.3
        y_offset = -bounce_amount // 2
    else:
        scale_factor = 1.0
        y_offset = 0
    
    # Create score text with glow effect
    font = pygame.font.Font(None, int(120 * scale_factor))
    score_text = font.render(str(score), True, COLORS['text_primary'])
    
    # Glow effect
    glow_font = pygame.font.Font(None, int(125 * scale_factor))
    glow_text = glow_font.render(str(score), True, COLORS['accent_1'])
    
    # Position text
    text_rect = score_text.get_rect()
    glow_rect = glow_text.get_rect()
    
    final_x = x - text_rect.width // 2
    final_y = y - text_rect.height // 2 + y_offset
    
    # Draw glow first (slightly offset)
    for dx in [-2, -1, 0, 1, 2]:
        for dy in [-2, -1, 0, 1, 2]:
            if dx != 0 or dy != 0:
                surface.blit(glow_text, (final_x - glow_rect.width // 2 + text_rect.width // 2 + dx, final_y + dy))
    
    # Draw main score
    surface.blit(score_text, (final_x, final_y))

def draw_key_indicators(surface, x, y, keys_dict, joystick_dict, labels, is_robot1=True):
    """Draw fancy key press indicators including joystick state"""
    global frame_count
    
    key_size = 40
    key_spacing = 50
    start_y = y
    
    # Arrange keys in cross pattern for arrows, WASD layout for robot2
    if is_robot1:
        positions = [
            (x + key_spacing, start_y),  # UP
            (x + key_spacing, start_y + key_size + 10),  # DOWN  
            (x, start_y + key_size + 10),  # LEFT
            (x + key_spacing + key_size + 10, start_y + key_size + 10),  # RIGHT
        ]
        keys = [pygame.K_UP, pygame.K_DOWN, pygame.K_LEFT, pygame.K_RIGHT]
        symbols = ["↑", "↓", "←", "→"]
        
        for i, (key, (kx, ky), symbol) in enumerate(zip(keys, positions, symbols)):
            pressed = keys_dict[key]
            
            # Key color and animation
            if pressed:
                # Pressed key - bright and pulsing
                pulse = (math.sin(frame_count * 0.4) + 1) / 2
                key_color = tuple(int(COLORS['accent_1'][j] * (0.7 + 0.3 * pulse)) for j in range(3))
                text_color = COLORS['bg_primary']
                glow = True
            else:
                # Unpressed key
                key_color = COLORS['bg_secondary']
                text_color = COLORS['text_secondary']
                glow = False
            
            # Draw key with glow if pressed
            if glow:
                draw_glow_rect(surface, key_color, (kx, ky, key_size, key_size), 8, 2)
            else:
                draw_rounded_rect(surface, key_color, (kx, ky, key_size, key_size), 8)
            
            # Draw key symbol
            font = pygame.font.SysFont('arial', 24)
            text = font.render(symbol, True, text_color)
            text_rect = text.get_rect(center=(kx + key_size//2, ky + key_size//2))
            surface.blit(text, text_rect)
    else:
        # Robot 2 - show both WASD and joystick
        positions = [
            (x + key_spacing, start_y),  # W/Up
            (x + key_spacing, start_y + key_size + 10),  # S/Down
            (x, start_y + key_size + 10),  # A/Left
            (x + key_spacing + key_size+ 10, start_y + key_size + 10),  # D/Right
        ]
        keys = [pygame.K_w, pygame.K_s, pygame.K_a, pygame.K_d]
        joy_keys = ['up', 'down', 'left', 'right']
        symbols = ["↑", "↓", "←", "→"]
        
        for i, (key, joy_key, (kx, ky), symbol) in enumerate(zip(keys, joy_keys, positions, symbols)):
            # Check if either keyboard or joystick is pressed
            kbd_pressed = keys_dict[key]
            joy_pressed = joystick_dict.get(joy_key, False)
            pressed = kbd_pressed or joy_pressed
            
            # Key color and animation
            if pressed:
                # Different color based on input source
                if kbd_pressed and joy_pressed:
                    # Both pressed - special color
                    pulse = (math.sin(frame_count * 0.4) + 1) / 2
                    key_color = tuple(int(COLORS['accent_3'][j] * (0.7 + 0.3 * pulse)) for j in range(3))
                elif joy_pressed:
                    # Joystick pressed - accent color 2
                    pulse = (math.sin(frame_count * 0.4) + 1) / 2
                    key_color = tuple(int(COLORS['accent_2'][j] * (0.7 + 0.3 * pulse)) for j in range(3))
                else:
                    # Keyboard pressed - accent color 1
                    pulse = (math.sin(frame_count * 0.4) + 1) / 2
                    key_color = tuple(int(COLORS['accent_1'][j] * (0.7 + 0.3 * pulse)) for j in range(3))
                
                text_color = COLORS['bg_primary']
                glow = True
            else:
                # Unpressed key
                key_color = COLORS['bg_secondary']
                text_color = COLORS['text_secondary']
                glow = False
            
            # Draw key with glow if pressed
            if glow:
                draw_glow_rect(surface, key_color, (kx, ky, key_size, key_size), 8, 2)
            else:
                draw_rounded_rect(surface, key_color, (kx, ky, key_size, key_size), 8)
            
            # Draw key symbol
            font = pygame.font.SysFont('arial', 24)
            text = font.render(symbol, True, text_color)
            text_rect = text.get_rect(center=(kx + key_size//2, ky + key_size//2))
            surface.blit(text, text_rect)

def update_robot1_state():
    """Update robot1 state based on currently pressed keys with rate limiting"""
    if not can_send_command(robot1_state):
        return  # Skip if not enough time has passed
        
    new_pitch = 0.0
    new_yaw = 0.0
    
    if robot1_keys[pygame.K_UP]:
        new_pitch = 0.05
    elif robot1_keys[pygame.K_DOWN]:
        new_pitch = -0.05
    
    if robot1_keys[pygame.K_LEFT]:
        new_yaw = 80
    elif robot1_keys[pygame.K_RIGHT]:
        new_yaw = -80
    
    # Only send command if state has changed or if we're sending a stop command
    if (new_pitch != robot1_state['pitch'] or new_yaw != robot1_state['yaw']):
        robot1_state['pitch'] = new_pitch
        robot1_state['yaw'] = new_yaw
        robot1_queue.put((robot1_state['pitch'], robot1_state['yaw']))
        update_last_command_time(robot1_state)

def update_robot2_state():
    """Update robot2 state based on currently pressed keys/joystick with rate limiting"""
    if not can_send_command(robot2_state):
        return  # Skip if not enough time has passed
        
    new_pitch = 0.0
    new_yaw = 0.0
    
    # Check both keyboard and joystick inputs
    up_pressed = robot2_keys[pygame.K_w] or robot2_joystick.get('up', False)
    down_pressed = robot2_keys[pygame.K_s] or robot2_joystick.get('down', False)
    left_pressed = robot2_keys[pygame.K_a] or robot2_joystick.get('left', False)
    right_pressed = robot2_keys[pygame.K_d] or robot2_joystick.get('right', False)
    
    if up_pressed:
        new_pitch = 0.05
    elif down_pressed:
        new_pitch = -0.05
    
    if left_pressed:
        new_yaw = 80
    elif right_pressed:
        new_yaw = -80
    
    # Only send command if state has changed or if we're sending a stop command
    if (new_pitch != robot2_state['pitch'] or new_yaw != robot2_state['yaw']):
        robot2_state['pitch'] = new_pitch
        robot2_state['yaw'] = new_yaw
        robot2_queue.put((robot2_state['pitch'], robot2_state['yaw']))
        update_last_command_time(robot2_state)

def robot2_has_input():
    """Check if robot2 has any active input (keyboard or joystick)"""
    kbd_active = any(robot2_keys.values())
    joy_active = any(robot2_joystick.values())
    return kbd_active or joy_active

def reset_scores():
    """Reset scores and game state"""
    global game_won, winner
    robot1_state['score'] = 0
    robot2_state['score'] = 0
    game_won = False
    winner = ""
    print("[Game] Scores reset!")

# BLE worker functions (unchanged from original)
async def robot1_ble_worker():
    global running
    try:
        async with BleakClient(ROBOT1_ADDRESS) as client:
            print("Connected to Robot 1")
            robot1_state['connected'] = True
            await client.start_notify(CHAR_NOTIFY_UUID, robot1_notification_handler)
            
            while running:
                try:
                    try:
                        command = robot1_queue.get_nowait()
                        if command == "QUIT":
                            break
                        elif isinstance(command, tuple) and len(command) == 2:
                            pitch_val, yaw_val = command
                            data = struct.pack("<ff", pitch_val, yaw_val)
                            st = time.time()
                            await client.write_gatt_char(CHAR_WRITE_UUID, data)
                            print(f"[PC -> Robot 1] Pitch={pitch_val:.4f}, Yaw={yaw_val:.4f} Time={time.time() - st:.4f}s")
                    except queue.Empty:
                        pass
                    
                    await asyncio.sleep(0.001)  # Slightly longer sleep since we're rate limiting
                    
                except Exception as e:
                    print(f"Error in Robot 1 BLE loop: {e}")
                    break
                    
            await client.stop_notify(CHAR_NOTIFY_UUID)
            print("Robot 1 BLE worker stopped")
            
    except Exception as e:
        print(f"Robot 1 BLE Connection Error: {e}")
        robot1_state['connected'] = False

async def robot2_ble_worker():
    global running
    try:
        async with BleakClient(ROBOT2_ADDRESS) as client:
            print("Connected to Robot 2")
            robot2_state['connected'] = True
            await client.start_notify(CHAR_NOTIFY_UUID, robot2_notification_handler)
            
            while running:
                try:
                    try:
                        command = robot2_queue.get_nowait()
                        if command == "QUIT":
                            break
                        elif isinstance(command, tuple) and len(command) == 2:
                            pitch_val, yaw_val = command
                            data = struct.pack("<ff", pitch_val, yaw_val)
                            st = time.time()
                            await client.write_gatt_char(CHAR_WRITE_UUID, data)
                            print(f"[PC -> Robot 2] Pitch={pitch_val:.4f}, Yaw={yaw_val:.4f} Time={time.time() - st:.4f}s")
                    except queue.Empty:
                        pass
                    
                    await asyncio.sleep(0.001)  # Slightly longer sleep since we're rate limiting
                    
                except Exception as e:
                    print(f"Error in Robot 2 BLE loop: {e}")
                    break
                    
            await client.stop_notify(CHAR_NOTIFY_UUID)
            print("Robot 2 BLE worker stopped")
            
    except Exception as e:
        print(f"Robot 2 BLE Connection Error: {e}")
        robot2_state['connected'] = False

def robot1_ble_thread_worker():
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    try:
        loop.run_until_complete(robot1_ble_worker())
    finally:
        loop.close()

def robot2_ble_thread_worker():
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    try:
        loop.run_until_complete(robot2_ble_worker())
    finally:
        loop.close()

def main():
    global running, robot1_keys, robot2_keys, frame_count, connection_pulse
    
    # Initialize joystick
    init_joystick()
    
    # Start BLE threads
    robot1_thread = threading.Thread(target=robot1_ble_thread_worker, daemon=True)
    robot2_thread = threading.Thread(target=robot2_ble_thread_worker, daemon=True)
    robot1_thread.start()
    robot2_thread.start()
    
    # Pygame setup
    pygame.init()
    screen = pygame.display.set_mode((1200, 800))
    pygame.display.set_caption("Balancio")
    clock = pygame.time.Clock()
    
    # Load fonts
    try:
        title_font = pygame.font.Font(None, 72)
        subtitle_font = pygame.font.Font(None, 28)
        section_font = pygame.font.Font(None, 32)
        text_font = pygame.font.Font(None, 24)
        small_font = pygame.font.Font(None, 20)
    except:
        # Fallback to default font
        title_font = pygame.font.Font(None, 72)
        subtitle_font = pygame.font.Font(None, 28)
        section_font = pygame.font.Font(None, 32)
        text_font = pygame.font.Font(None, 24)
        small_font = pygame.font.Font(None, 20)
    
    while running:
        frame_count += 1
        connection_pulse += 0.05
        
        # Update joystick state
        update_joystick_state()
        
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_SPACE:
                    reset_scores()
                elif event.key in robot1_keys:
                    robot1_keys[event.key] = True
                elif event.key in robot2_keys:
                    robot2_keys[event.key] = True
            elif event.type == pygame.KEYUP:
                if event.key in robot1_keys:
                    robot1_keys[event.key] = False
                elif event.key in robot2_keys:
                    robot2_keys[event.key] = False
            elif event.type == pygame.JOYBUTTONDOWN:
                print(f"Joystick button {event.button} pressed")
        
        # Update robot states with rate limiting
        if any(robot1_keys.values()):
            update_robot1_state()
        else:
            # Send stop command only once when no keys are pressed
            if (robot1_state['pitch'] != 0.0 or robot1_state['yaw'] != 0.0) and can_send_command(robot1_state):
                robot1_state['pitch'] = 0.0
                robot1_state['yaw'] = 0.0
                robot1_queue.put((robot1_state['pitch'], robot1_state['yaw']))
                update_last_command_time(robot1_state)
        
        if robot2_has_input():
            update_robot2_state()
        else:
            # Send stop command only once when no keys/joystick are pressed
            if (robot2_state['pitch'] != 0.0 or robot2_state['yaw'] != 0.0) and can_send_command(robot2_state):
                robot2_state['pitch'] = 0.0
                robot2_state['yaw'] = 0.0
                robot2_queue.put((robot2_state['pitch'], robot2_state['yaw']))
                update_last_command_time(robot2_state)
        
        # Draw everything
        # Animated background
        bg_shift = int(math.sin(frame_count * 0.01) * 5)
        for y in range(0, 800, 40):
            color_intensity = int(15 + 10 * math.sin((y + bg_shift) * 0.02))
            pygame.draw.line(screen, (color_intensity, color_intensity, color_intensity + 10), (0, y), (1200, y))
        
        # Main background
        screen.fill(COLORS['bg_primary'])
        
        # Animated title with glow
        title_glow = (math.sin(frame_count * 0.02) + 1) / 2
        title_color = tuple(int(COLORS['text_primary'][i] * (0.8 + 0.2 * title_glow)) for i in range(3))
        
        title_text = title_font.render("BALANCIO", True, title_color)
        title_rect = title_text.get_rect(center=(600, 60))
        
        # Title glow effect
        screen.blit(title_text, title_rect)
        
        # Subtitle with joystick info
        if joystick_connected:
            subtitle_text = subtitle_font.render(f"Usa las flechas y WASD/Joystick para controlar los robots", True, COLORS['text_secondary'])
        else:
            subtitle_text = subtitle_font.render(f"Usa las flechas y WASD para controlar los robots", True, COLORS['text_secondary'])
        subtitle_rect = subtitle_text.get_rect(center=(600, 100))
        screen.blit(subtitle_text, subtitle_rect)
        
        # Robot panels
        # Robot 1 (Left)
        draw_robot_visualizer(screen, 50, 150, 350, 300, robot1_state, COLORS['accent_2'], 
                            any(robot1_keys.values()), True)
        
        # Robot 1 title and status
        r1_title = section_font.render("ROBOT 1", True, COLORS['text_primary'])
        screen.blit(r1_title, (60, 160))
        
        r1_subtitle = text_font.render("(Flechas)", True, COLORS['text_primary'])
        screen.blit(r1_subtitle, (60, 190))
        
        # Status indicator
        status_color = COLORS['warning'] if robot1_state['fallen'] else COLORS['success'] if robot1_state['connected'] else COLORS['neutral']
        status_text = "CAÍDO" if robot1_state['fallen'] else "CONECTADO" if robot1_state['connected'] else "DESCONECTADO"
        status_render = text_font.render(f"Estado: {status_text}", True, status_color)
        screen.blit(status_render, (60, 220))
        
        # Robot 1 controls
        draw_key_indicators(screen, 250, 160, robot1_keys, {}, ["↑", "↓", "←", "→"], True)
        
        # Robot 1 score
        draw_score_display(screen, robot1_state['score'], 225, 380, score_bounce[0])
        
        # Robot 2 (Right)
        draw_robot_visualizer(screen, 800, 150, 350, 300, robot2_state, COLORS['accent_3'], 
                            robot2_has_input(), False)
        
        # Robot 2 title and status  
        r2_title = section_font.render("ROBOT 2", True, COLORS['text_primary'])
        screen.blit(r2_title, (810, 160))
        
        if joystick_connected:
            r2_subtitle = text_font.render("(WASD/Joystick)", True, COLORS['text_primary'])
        else:
            r2_subtitle = text_font.render("(WASD)", True, COLORS['text_primary'])
        screen.blit(r2_subtitle, (810, 190))
        
        # Status indicator
        status_color = COLORS['warning'] if robot2_state['fallen'] else COLORS['success'] if robot2_state['connected'] else COLORS['neutral']
        status_text = "CAÍDO" if robot2_state['fallen'] else "CONECTADO" if robot2_state['connected'] else "DESCONECTADO"
        status_render = text_font.render(f"Estado: {status_text}", True, status_color)
        screen.blit(status_render, (810, 220))
        
        # Robot 2 controls
        draw_key_indicators(screen, 1000, 160, robot2_keys, robot2_joystick, ["W", "S", "A", "D"], False)
        
        # Robot 2 score
        draw_score_display(screen, robot2_state['score'], 975, 380, score_bounce[1])
        
        # Center divider with animated elements
        pygame.draw.line(screen, COLORS['accent_1'], (600, 150), (600, 450), 3)
        
        # VS indicator
        vs_text = section_font.render("VS", True, COLORS['accent_1'])
        vs_rect = vs_text.get_rect(center=(600, 320))
        pygame.draw.ellipse(screen, COLORS['bg_secondary'], vs_rect.inflate(20, 20))
        screen.blit(vs_text, vs_rect)
        
        # Game instructions
        instr_y = 500
        instructions = [
            "¡El primer robot en llegar a 5 puntos gana!"
        ]
        
        for i, instr in enumerate(instructions):
            text = subtitle_font.render(instr, True, COLORS['text_secondary'])
            rect = text.get_rect(center=(600, instr_y + i * 25))
            screen.blit(text, rect)
        
        # Winner announcement with spectacular effects
        if game_won:
            # Semi-transparent overlay
            overlay = pygame.Surface((1200, 800))
            overlay.set_alpha(180)
            overlay.fill(COLORS['bg_primary'])
            screen.blit(overlay, (0, 0))
            
            # Winner text with massive glow effect
            winner_pulse = (math.sin(frame_count * 0.1) + 1) / 2
            winner_color = tuple(int(COLORS['gold'][i] * (0.7 + 0.3 * winner_pulse)) for i in range(3))
            
            winner_text = title_font.render(f"¡{winner} GANADOR!", True, winner_color)
            winner_rect = winner_text.get_rect(center=(600, 350))
            
            # Massive glow effect for winner text
            radius = 0
            glow_alpha = max(5, 30 - radius)
            glow_surface = pygame.Surface((winner_rect.width + radius*4, winner_rect.height + radius*4), pygame.SRCALPHA)
            glow_text = title_font.render(f"¡{winner} GANADOR!", True, (*COLORS['gold'][:3], glow_alpha))
            glow_rect = glow_text.get_rect(center=(glow_surface.get_width()//2, glow_surface.get_height()//2))
            glow_surface.blit(glow_text, glow_rect)
            screen.blit(glow_surface, (winner_rect.x - radius*2, winner_rect.y - radius*2))
            
            screen.blit(winner_text, winner_rect)
            
            # Animated sparkles around winner text
            for i in range(20):
                sparkle_x = winner_rect.centerx + math.cos(frame_count * 0.05 + i * 0.3) * (150 + 50 * math.sin(i))
                sparkle_y = winner_rect.centery + math.sin(frame_count * 0.05 + i * 0.3) * (80 + 30 * math.cos(i))
                sparkle_size = int(3 + 2 * math.sin(frame_count * 0.1 + i))
                sparkle_alpha = int(255 * (math.sin(frame_count * 0.08 + i * 0.5) + 1) / 2)
                
                sparkle_surface = pygame.Surface((sparkle_size * 2, sparkle_size * 2), pygame.SRCALPHA)
                pygame.draw.circle(sparkle_surface, (*COLORS['gold'][:3], sparkle_alpha), (sparkle_size, sparkle_size), sparkle_size)
                screen.blit(sparkle_surface, (sparkle_x - sparkle_size, sparkle_y - sparkle_size))
            
            # Reset instruction with pulsing effect
            reset_pulse = (math.sin(frame_count * 0.15) + 1) / 2
            reset_color = tuple(int(COLORS['text_primary'][i] * (0.6 + 0.4 * reset_pulse)) for i in range(3))
            reset_text = subtitle_font.render("Presiona ESPACIO para jugar de nuevo", True, reset_color)
            reset_rect = reset_text.get_rect(center=(600, 450))
            
            # Background for reset text
            bg_rect = reset_rect.inflate(40, 20)
            draw_rounded_rect(screen, (*COLORS['bg_secondary'], 200), bg_rect, 10)
            screen.blit(reset_text, reset_rect)
        
        # GitHub attribution with subtle animation
        github_alpha = int(150 + 50 * math.sin(frame_count * 0.03))
        github_color = (*COLORS['text_secondary'][:3], github_alpha)
        github_text = small_font.render("Software y hardware libre - github.com/alvgaona/balancio-kit", True, COLORS['text_secondary'])
        github_rect = github_text.get_rect(center=(600, 770))
        screen.blit(github_text, github_rect)
        
        # Performance indicator (FPS counter)
        fps_text = small_font.render(f"FPS: {int(clock.get_fps())}", True, COLORS['neutral'])
        screen.blit(fps_text, (10, 10))
        
        # Joystick status indicator
        if joystick_connected:
            joy_status = small_font.render(f"Joystick: {joystick.get_name()}", True, COLORS['success'])
            screen.blit(joy_status, (10, 30))
        else:
            joy_status = small_font.render("Joystick: No conectado", True, COLORS['warning'])
            screen.blit(joy_status, (10, 30))
        
        # Rate limiting status indicators
        rate_y = 70
        
        # Robot 1 rate limiting status
        time_since_last_cmd1 = time.time() - robot1_state['last_command_time']
        can_send1 = can_send_command(robot1_state)
        rate_color1 = COLORS['success'] if can_send1 else COLORS['warning']
        next_cmd_time1 = max(0, COMMAND_INTERVAL - time_since_last_cmd1)
        rate_text1 = small_font.render(f"R1: {'READY' if can_send1 else f'{next_cmd_time1:.2f}s'}", True, rate_color1)
        screen.blit(rate_text1, (10, rate_y))
        
        # Robot 2 rate limiting status
        time_since_last_cmd2 = time.time() - robot2_state['last_command_time']
        can_send2 = can_send_command(robot2_state)
        rate_color2 = COLORS['success'] if can_send2 else COLORS['warning']
        next_cmd_time2 = max(0, COMMAND_INTERVAL - time_since_last_cmd2)
        rate_text2 = small_font.render(f"R2: {'READY' if can_send2 else f'{next_cmd_time2:.2f}s'}", True, rate_color2)
        screen.blit(rate_text2, (10, rate_y + 20))
        
        # Connection status indicators
        conn_y = rate_y + 50
        if robot1_state['connected']:
            conn1_text = small_font.render("Robot 1", True, COLORS['success'])
        else:
            conn1_text = small_font.render("Robot 1", True, COLORS['warning'])
        screen.blit(conn1_text, (10, conn_y))
        
        if robot2_state['connected']:
            conn2_text = small_font.render("Robot 2", True, COLORS['success'])
        else:
            conn2_text = small_font.render("Robot 2", True, COLORS['warning'])
        screen.blit(conn2_text, (10, conn_y + 20))
                
        pygame.display.flip()
        clock.tick(60)  # 60 FPS for smooth animations
    
    # Cleanup
    print("Shutting down...")
    robot1_queue.put("QUIT")
    robot2_queue.put("QUIT")
    
    if robot1_thread.is_alive():
        robot1_thread.join(timeout=3.0)
    if robot2_thread.is_alive():
        robot2_thread.join(timeout=3.0)
    
    pygame.quit()
    print("Shutdown complete.")

if __name__ == "__main__":
    main()