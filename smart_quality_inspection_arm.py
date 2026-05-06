import cv2
import numpy as np
import pandas as pd
import math
import time
from datetime import datetime

from robodk.robolink import Robolink
from robodk.robomath import transl, rotx

CAMERA_INDEX = 0
DEFECT_AREA_THRESHOLD = 500
REPORT_FILE = "inspection_report.csv"

PICK_X = 300
PICK_Y = 0
PICK_Z = 100

GOOD_BIN = (500, -200, 100)
DEFECT_BIN = (500, 200, 100)


def detect_defect(frame):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5, 5), 0)

    _, thresh = cv2.threshold(
        blur, 80, 255, cv2.THRESH_BINARY_INV
    )

    kernel = np.ones((5, 5), np.uint8)
    cleaned = cv2.morphologyEx(thresh, cv2.MORPH_OPEN, kernel)

    contours, _ = cv2.findContours(
        cleaned, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )

    defect_found = False
    defect_area = 0

    for cnt in contours:
        area = cv2.contourArea(cnt)

        if area > DEFECT_AREA_THRESHOLD:
            defect_found = True
            defect_area += area

            x, y, w, h = cv2.boundingRect(cnt)

            cv2.rectangle(
                frame,
                (x, y),
                (x + w, y + h),
                (0, 0, 255),
                2
            )

            cv2.putText(
                frame,
                "DEFECT",
                (x, y - 10),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 0, 255),
                2
            )

    status = "DEFECTIVE" if defect_found else "GOOD"

    return status, defect_area, frame


def inverse_kinematics_2link(x, y, l1=200, l2=200):
    distance = math.sqrt(x**2 + y**2)

    if distance > l1 + l2:
        raise ValueError("Target out of range")

    cos_theta2 = (
        (x**2 + y**2 - l1**2 - l2**2)
        / (2 * l1 * l2)
    )

    cos_theta2 = max(min(cos_theta2, 1), -1)

    theta2 = math.acos(cos_theta2)

    theta1 = math.atan2(y, x) - math.atan2(
        l2 * math.sin(theta2),
        l1 + l2 * math.cos(theta2)
    )

    return math.degrees(theta1), math.degrees(theta2)


class RoboDKArm:
    def __init__(self):
        self.RDK = Robolink()
        self.robot = self.RDK.Item("", 2)

        if not self.robot.Valid():
            raise Exception("Robot not found")

    def move_to_position(self, x, y, z):
        target_pose = transl(x, y, z) * rotx(math.radians(180))
        self.robot.MoveJ(target_pose)

    def pick_object(self):
        self.move_to_position(PICK_X, PICK_Y, PICK_Z + 100)
        self.move_to_position(PICK_X, PICK_Y, PICK_Z)

        print("Pick")

        time.sleep(0.5)

        self.move_to_position(PICK_X, PICK_Y, PICK_Z + 100)

    def place_object(self, bin_position):
        x, y, z = bin_position

        self.move_to_position(x, y, z + 100)
        self.move_to_position(x, y, z)

        print("Place")

        time.sleep(0.5)

        self.move_to_position(x, y, z + 100)

    def process_item(self, status):
        self.pick_object()

        if status == "DEFECTIVE":
            self.place_object(DEFECT_BIN)
        else:
            self.place_object(GOOD_BIN)


def generate_report(item_id, status, defect_area):
    data = {
        "Item ID": [item_id],
        "Status": [status],
        "Defect Area": [defect_area],
        "Timestamp": [
            datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        ]
    }

    df = pd.DataFrame(data)

    try:
        old_df = pd.read_csv(REPORT_FILE)
        final_df = pd.concat(
            [old_df, df],
            ignore_index=True
        )

    except FileNotFoundError:
        final_df = df

    final_df.to_csv(REPORT_FILE, index=False)

    print("Report Saved")


def main():
    cap = cv2.VideoCapture(CAMERA_INDEX)

    if not cap.isOpened():
        print("Camera not found")
        return

    arm = RoboDKArm()

    item_id = 1

    while True:
        ret, frame = cap.read()

        if not ret:
            break

        status, defect_area, output_frame = detect_defect(frame)

        cv2.putText(
            output_frame,
            f"Status: {status}",
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            1,
            (0, 255, 0)
            if status == "GOOD"
            else (0, 0, 255),
            2
        )

        cv2.imshow(
            "Smart Quality Inspection",
            output_frame
        )

        key = cv2.waitKey(1)

        if key == ord('i'):
            print(f"Item {item_id}")

            shoulder, elbow = inverse_kinematics_2link(
                PICK_X,
                PICK_Y
            )

            print("Shoulder:", shoulder)
            print("Elbow:", elbow)

            arm.process_item(status)

            generate_report(
                item_id,
                status,
                defect_area
            )

            item_id += 1

        elif key == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
