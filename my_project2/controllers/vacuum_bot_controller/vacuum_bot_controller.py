from controller import Robot, Supervisor, Camera
import cv2, numpy as np
import math

TIME_STEP = 64
robot = Supervisor()

camera = robot.getDevice("camera")
camera.enable(TIME_STEP)

# Touch sensor
touch = robot.getDevice("touch sensor")
touch.enable(TIME_STEP)

left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
for m in (left_motor, right_motor):
    m.setPosition(float('inf'))
    m.setVelocity(0)

MAX_SPEED = 4.0
SPIN_SPEED = 0.5
#SPIN_SPEED = 0

ball_defs = ["GOLF_BALL1", "GOLF_BALL2", "GOLF_BALL3"]  # add more names if you have more
balls = [robot.getFromDef(name) for name in ball_defs if robot.getFromDef(name)]
print(f"Tracking {len(balls)} golf balls...")

def wb_image_to_bgr(image, width, height):
    arr = np.frombuffer(image, np.uint8).reshape((height, width, 4))
    return cv2.cvtColor(arr, cv2.COLOR_BGRA2BGR)

def detect_white_ball(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 0, 100), (180, 80, 255))
    
    cv2.waitKey(1)
    mask = cv2.GaussianBlur(mask, (9, 9), 2)
    mask = cv2.equalizeHist(mask)
    mask = cv2.adaptiveThreshold(mask, 255, cv2.ADAPTIVE_THRESH_MEAN_C,
                             cv2.THRESH_BINARY, 11, 5)
    cv2.imshow("mask", mask)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    for cnt in contours:
        # Approximate the shape
        approx = cv2.approxPolyDP(cnt, 0.04 * cv2.arcLength(cnt, True), True)
        area = cv2.contourArea(cnt)

        # Skip small or huge blobs
        if area < 50 or area > 5000:
            print(area)
            continue

        # If shape looks like a square (4 sides, roughly equal), remove it
        if len(approx) == 4:
            cv2.drawContours(mask, [cnt], -1, 0, -1)  # fill with black (ignore)
            
    circles = cv2.HoughCircles(mask, cv2.HOUGH_GRADIENT, dp=1.2, minDist=20,
                               param1=50, param2=20, minRadius=2, maxRadius=100)
    if circles is not None:
        circles = np.uint16(np.around(circles))
        x, y, r = circles[0, 0]
        print(f"Ball detected at ({x},{y}) with r={r}")
        return x, y, r         

while robot.step(TIME_STEP) != -1:

    # Read sensor
    t = touch.getValue()

    image = camera.getImage()
    frame = wb_image_to_bgr(image, camera.getWidth(), camera.getHeight())
    
    
    
    ball = detect_white_ball(frame)
    print(ball)
    if ball:
        x, y, r = ball
        error = x - camera.getWidth()/2
        left_speed = MAX_SPEED * (1 - 0.003 * error)
        right_speed = MAX_SPEED * (1 + 0.003 * error)
        left_motor.setVelocity(-left_speed)
        right_motor.setVelocity(-right_speed)
        print(r, t)
        print("going towards ball")
        
        # simulate suction when close enough          
        if t > 0 and balls:
            print("Touch contact detected — checking for nearby ball...")
            
            # Get robot position
            robot_pos = robot.getSelf().getField("translation").getSFVec3f()
            nearest_ball = None
            nearest_dist = 999
            
            # Find nearest ball in front
            for b in balls:
                if b is None:
                    continue
                ball_pos = b.getField("translation").getSFVec3f()
                dx = robot_pos[0] - ball_pos[0]
                dz = robot_pos[2] - ball_pos[2]
                dist = math.sqrt(dx*dx + dz*dz)
                print(dist)
                if dist < nearest_dist:
                    nearest_dist = dist
                    nearest_ball = b
    
            # If close enough, remove it
            if nearest_ball and nearest_dist < 0.15:
                print(f"Vacuumed ball at distance {nearest_dist:.2f}")
                nearest_ball.remove()
                balls.remove(nearest_ball)
    
                # Stop briefly after suction
                left_motor.setVelocity(0)
                right_motor.setVelocity(0)
    
                if not balls:
                    print("All balls vacuumed! Mission complete.")
                    break
                
    else:
        # spin slowly to search
        left_motor.setVelocity(SPIN_SPEED)
        right_motor.setVelocity(-SPIN_SPEED)
        print("searching")
