"""
IMU 3D Visualizer — Madgwick quaternion edition
Pairs with mpu6050_madgwick.ino
 
Now receives Roll, Pitch, AND Yaw from the Arduino.
Full 3-axis rotation with no gimbal lock artifacts.
"""
 
import serial
import sys
import pygame
from pygame.locals import *
from OpenGL.GL import *
from OpenGL.GLU import *
 
# ── Configuration ──────────────────────────────────────
SERIAL_PORT = '/dev/cu.usbmodem101'  # Change to match your port
BAUD_RATE = 115200
WINDOW_W, WINDOW_H = 800, 600
 
# ── Serial Setup ───────────────────────────────────────
try:
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.01)
    ser.flushInput()
except serial.SerialException as e:
    print(f"Could not open serial port {SERIAL_PORT}: {e}")
    print("Available ports:")
    import serial.tools.list_ports
    for p in serial.tools.list_ports.comports():
        print(f"  {p.device} - {p.description}")
    sys.exit(1)
 
# ── Pygame / OpenGL Setup ─────────────────────────────
pygame.init()
display = (WINDOW_W, WINDOW_H)
pygame.display.set_mode(display, DOUBLEBUF | OPENGL)
pygame.display.set_caption("MPU-6050 Madgwick Visualizer")
glEnable(GL_DEPTH_TEST)
glClearColor(0.08, 0.08, 0.12, 1.0)
 
font = pygame.font.SysFont('Consolas', 22)
 
# ── State ──────────────────────────────────────────────
roll, pitch, yaw = 0.0, 0.0, 0.0
 
 
def parse_serial_line(line: str):
    """Parse 'Roll:XX.XX\tPitch:YY.YY\tYaw:ZZ.ZZ'"""
    try:
        parts = line.replace('\t', ' ').split()
        r, p, y = None, None, None
        for part in parts:
            if part.startswith('Roll:'):
                r = float(part.split(':')[1])
            elif part.startswith('Pitch:'):
                p = float(part.split(':')[1])
            elif part.startswith('Yaw:'):
                y = float(part.split(':')[1])
        if r is not None and p is not None:
            return r, p, y if y is not None else 0.0
    except (ValueError, IndexError):
        pass
    return None
 
 
def draw_board():
    """Draw PCB-like board with orientation markers."""
    # Main board body
    glBegin(GL_QUADS)
 
    # Top face (lighter)
    glColor3f(0.15, 0.55, 0.95)
    glVertex3f(-2, 0.1, -1)
    glVertex3f(2, 0.1, -1)
    glVertex3f(2, 0.1, 1)
    glVertex3f(-2, 0.1, 1)
 
    # Bottom face (darker)
    glColor3f(0.08, 0.3, 0.6)
    glVertex3f(-2, -0.1, -1)
    glVertex3f(2, -0.1, -1)
    glVertex3f(2, -0.1, 1)
    glVertex3f(-2, -0.1, 1)
 
    # Left side
    glColor3f(0.12, 0.42, 0.78)
    glVertex3f(-2, -0.1, -1)
    glVertex3f(-2, 0.1, -1)
    glVertex3f(-2, 0.1, 1)
    glVertex3f(-2, -0.1, 1)
 
    # Right side
    glVertex3f(2, -0.1, -1)
    glVertex3f(2, 0.1, -1)
    glVertex3f(2, 0.1, 1)
    glVertex3f(2, -0.1, 1)
 
    # Front side
    glColor3f(0.1, 0.38, 0.72)
    glVertex3f(-2, -0.1, -1)
    glVertex3f(2, -0.1, -1)
    glVertex3f(2, 0.1, -1)
    glVertex3f(-2, 0.1, -1)
 
    # Back side
    glVertex3f(-2, -0.1, 1)
    glVertex3f(2, -0.1, 1)
    glVertex3f(2, 0.1, 1)
    glVertex3f(-2, 0.1, 1)
    glEnd()
 
    # Front arrow (red triangle) — shows which direction is "forward"
    glBegin(GL_TRIANGLES)
    glColor3f(1.0, 0.2, 0.2)
    glVertex3f(0, 0.11, -1.0)
    glVertex3f(-0.25, 0.11, -0.6)
    glVertex3f(0.25, 0.11, -0.6)
    glEnd()
 
    # Small chip rectangle on top (represents the MPU-6050)
    glBegin(GL_QUADS)
    glColor3f(0.2, 0.2, 0.2)
    glVertex3f(-0.3, 0.11, -0.2)
    glVertex3f(0.3, 0.11, -0.2)
    glVertex3f(0.3, 0.11, 0.2)
    glVertex3f(-0.3, 0.11, 0.2)
    glEnd()
 
 
def draw_reference_grid():
    """Draw a faint ground grid for spatial reference."""
    glBegin(GL_LINES)
    glColor3f(0.2, 0.2, 0.25)
    grid_size = 5
    spacing = 0.5
    y = -2.0
    i = -grid_size
    while i <= grid_size:
        glVertex3f(i, y, -grid_size)
        glVertex3f(i, y, grid_size)
        glVertex3f(-grid_size, y, i)
        glVertex3f(grid_size, y, i)
        i += spacing
    glEnd()
 
 
def draw_hud():
    """Draw text overlay with current angles."""
    glMatrixMode(GL_PROJECTION)
    glPushMatrix()
    glLoadIdentity()
    glOrtho(0, WINDOW_W, WINDOW_H, 0, -1, 1)
    glMatrixMode(GL_MODELVIEW)
    glPushMatrix()
    glLoadIdentity()
    glDisable(GL_DEPTH_TEST)
 
    text_surface = pygame.Surface(display, pygame.SRCALPHA)
    lines = [
        f"Roll:  {roll:+8.2f} deg",
        f"Pitch: {pitch:+8.2f} deg",
        f"Yaw:   {yaw:+8.2f} deg",
    ]
    for i, text in enumerate(lines):
        rendered = font.render(text, True, (220, 220, 220))
        text_surface.blit(rendered, (20, 20 + i * 28))
 
    # Filter info
    info = font.render("Madgwick Quaternion Filter", True, (120, 120, 140))
    text_surface.blit(info, (20, WINDOW_H - 40))
 
    text_data = pygame.image.tostring(text_surface, "RGBA", True)
    glRasterPos2f(0, 0)
    glDrawPixels(WINDOW_W, WINDOW_H, GL_RGBA, GL_UNSIGNED_BYTE, text_data)
 
    glEnable(GL_DEPTH_TEST)
    glMatrixMode(GL_PROJECTION)
    glPopMatrix()
    glMatrixMode(GL_MODELVIEW)
    glPopMatrix()
 
 
# ── Main Loop ──────────────────────────────────────────
clock = pygame.time.Clock()
 
while True:
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            ser.close()
            pygame.quit()
            sys.exit(0)
 
    # Read all available serial lines, keep the latest valid one
    while ser.in_waiting:
        try:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            result = parse_serial_line(line)
            if result:
                roll, pitch, yaw = result
        except Exception:
            pass
 
    # Render
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
    glLoadIdentity()
    gluPerspective(45, WINDOW_W / WINDOW_H, 0.1, 50.0)
    glTranslatef(0.0, 0.0, -7)
 
    # Draw the static reference grid first
    draw_reference_grid()
 
    # Apply rotations — order matters: yaw → pitch → roll
    glRotatef(yaw,   0, 1, 0)
    glRotatef(pitch, 1, 0, 0)
    glRotatef(roll,  0, 0, 1)
    draw_board()
 
    draw_hud()
 
    pygame.display.flip()
    clock.tick(60)
