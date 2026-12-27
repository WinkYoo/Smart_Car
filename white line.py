import cv2
import numpy as np

CAMERA_INDEX = 0

# ===== 把 02 取色器调出来的参数填在这里 =====
LOWER = np.array([0, 0, 180])     # H, S, V 最小值
UPPER = np.array([180, 60, 255])  # H, S, V 最大值
# ============================================

MIN_AREA = 800  # 过滤小噪点的面积阈值，白线太细就调小，误检多就调大

cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_DSHOW)
if not cap.isOpened():
    print("摄像头打不开，请修改 CAMERA_INDEX")
    exit()

save_count = 0  # 记录保存了几张截图

while True:
    ret, frame = cap.read()
    if not ret:
        break

    # 1. 转 HSV + 阈值提取白色
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, LOWER, UPPER)

    # 2. 开运算去噪：先腐蚀再膨胀，去掉小白点、保留大块白线
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

    # 3. 找轮廓
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)

    # 4. 逐个轮廓筛选并画出来
    line_count = 0
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < MIN_AREA:
            continue  # 太小的当作噪点忽略

        line_count += 1
        # 最小外接矩形（能跟着白线的倾斜角度转）
        rect = cv2.minAreaRect(cnt)
        box = cv2.boxPoints(rect)
        box = np.intp(box)
        cv2.drawContours(frame, [box], 0, (0, 0, 255), 2)

        # 标出中心点坐标（以后给小车导航用）
        cx, cy = int(rect[0][0]), int(rect[0][1])
        cv2.circle(frame, (cx, cy), 5, (255, 0, 0), -1)
        cv2.putText(frame, f"({cx},{cy})", (cx + 10, cy),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 1)

    cv2.putText(frame, f"lines: {line_count}", (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)

    cv2.imshow("white line detect", frame)
    cv2.imshow("mask", mask)

    key = cv2.waitKey(1) & 0xFF
    if key == ord('q'):
        break
    elif key == ord('s'):
        # 保存原图和结果图，方便发给队友和写报告
        cv2.imwrite(f"save_{save_count}_raw.jpg", frame)
        cv2.imwrite(f"save_{save_count}_mask.jpg", mask)
        print(f"已保存 save_{save_count}_raw.jpg / _mask.jpg")
        save_count += 1

cap.release()
cv2.destroyAllWindows()
print("结束。共识别并保存了", save_count, "组截图。")
