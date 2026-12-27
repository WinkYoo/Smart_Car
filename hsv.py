import cv2
import numpy as np

CAMERA_INDEX = 0
init = {
    "H_min": 0, "H_max": 180,
    "S_min": 0, "S_max": 60,
    "V_min": 180, "V_max": 255,
}

def nothing(x):
    pass

cv2.namedWindow("panel")
for name, max_v in [("H_min", 180), ("H_max", 180),
                    ("S_min", 255), ("S_max", 255),
                    ("V_min", 255), ("V_max", 255)]:
    cv2.createTrackbar(name, "panel", init[name], max_v, nothing)

cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_DSHOW)
if not cap.isOpened():
    print("摄像头打不开，请修改脚本顶部的 CAMERA_INDEX")
    exit()

while True:
    ret, frame = cap.read()
    if not ret:
        break

    # 读取滑块当前数值
    h_min = cv2.getTrackbarPos("H_min", "panel")
    h_max = cv2.getTrackbarPos("H_max", "panel")
    s_min = cv2.getTrackbarPos("S_min", "panel")
    s_max = cv2.getTrackbarPos("S_max", "panel")
    v_min = cv2.getTrackbarPos("V_min", "panel")
    v_max = cv2.getTrackbarPos("V_max", "panel")

    # BGR 转 HSV（OpenCV 读进来的图默认是 BGR 格式）
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    # 颜色阈值筛选：在范围内的变白(255)，范围外的变黑(0)
    lower = np.array([h_min, s_min, v_min])
    upper = np.array([h_max, s_max, v_max])
    mask = cv2.inRange(hsv, lower, upper)

    # 把 mask 套回原图，看看选出来的是什么
    result = cv2.bitwise_and(frame, frame, mask=mask)

    cv2.imshow("original", frame)
    cv2.imshow("mask (white = selected)", mask)
    cv2.imshow("result", result)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        # 退出时自动打印当前参数，直接抄走
        print("=" * 40)
        print("请记下这组参数：")
        print("LOWER =", (h_min, s_min, v_min))
        print("UPPER =", (h_max, s_max, v_max))
        print("=" * 40)
        break

cap.release()
cv2.destroyAllWindows()