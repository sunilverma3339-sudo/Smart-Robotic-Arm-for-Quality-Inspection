Overview

This project simulates a robotic arm used for automated quality inspection in industrial environments. The system captures live images from a camera, detects defective products using OpenCV image processing, calculates robotic arm movement using inverse kinematics, and sorts items into good or defective bins using RoboDK simulation.

Features
Real-time defect detection using OpenCV
Conveyor inspection simulation
Robotic arm control with RoboDK
Inverse kinematics for arm positioning
Automatic sorting of defective products
CSV inspection report generation
Live camera feed monitoring
Technologies Used
Python
OpenCV
NumPy
Pandas
RoboDK
Computer Vision
Inverse Kinematics
Project Workflow
Capture image from camera
Process image using OpenCV
Detect defects using contour analysis
Calculate robotic arm joint angles
Move robotic arm using RoboDK
Sort product into:
Good Bin
Defective Bin
Save inspection report
Installation
Install Python Libraries
pip install opencv-python numpy pandas robodk
File Structure
project/
│
├── smart_quality_inspection_arm.py
├── inspection_report.csv
└── README.md
How to Run
python smart_quality_inspection_arm.py
Controls
Key	Action
i	Inspect current item
q	Quit application
Defect Detection Method

The system uses:

Grayscale conversion
Gaussian blur
Thresholding
Morphological operations
Contour detection

If contour area exceeds the threshold value, the item is marked as defective.

Inverse Kinematics

A 2-link planar robotic arm model is used.

The inverse kinematics algorithm calculates:

Shoulder angle
Elbow angle

for precise arm positioning.

Output
Live Inspection Window

Displays:

Camera feed
Defect markings
Inspection status
CSV Report

Generated automatically:

inspection_report.csv

Example:

Item ID	Status	Defect Area	Timestamp
1	GOOD	0	2026-05-06 12:30:00
2	DEFECTIVE	850	2026-05-06 12:31:10
Applications
Manufacturing industries
Smart factories
Automated quality control
Industrial robotics
Production line inspection
Future Improvements
Deep learning defect detection
YOLO-based object detection
Arduino hardware integration
Real conveyor belt implementation
IoT monitoring dashboard
Cloud report storage
Conclusion

This project demonstrates industrial automation using computer vision and robotics. It combines OpenCV-based defect detection with robotic arm simulation to create an intelligent quality inspection system.
