# Final Demo

## Project Description
This project basically loops the robot instructions from Demo 2. The robot is instructed to detect and follow the 
path of 5-8 arucoMarkers within range of less than 5 feet. It will follow the direction the arrows send it based, go the distance it calculates for the whole path. This was not much different than demo 2, where we just looped the code to
follow a path


## Hardware Initialization
### CV
~from demo 1 continues over go back to demo 1 if need to calibrate camera
Connect a camera to the Raspberry Pi and plug the Raspberry Pi into a monitor. 
Use "getImages_improved.py" to capture 20-30 images. These images contain a printed-out chessboard, 
taped to a flat surface, positioned in different places of the frame, at different angles & orientations; 
make sure to get all corners and edges. Then upload to "calibration_improved.py"; 
This will get the pictures from "getImages_improved.py" and use them to calculate the distortion and error.
Do note: the lower the "px RMS" the better. You are encouraged to delete the ones greater than 1.0 or even 0.5 for best results. 
Continue the loop until you are happy with the overall error. This will return a camera matrix in the form of a plk file that
"demo1_improved" will read and use these values to fix the distortion to the best of its ability. From there, 
firmly connect an LCD screen to the Pi and run the code. 

~New
Rest the PI somewhere on the robot where it is secure. Connect the Arduino to the PI thru
using a USB-A to USB-C. And connect the PI 
to a power source that is portable, like a portable battery. 

### Controls
Connect the lithium ion battery to the voltage monitor, motor shield, 
and Arduino circuit combination, but keep the switch off. When the correctly updated FinalDemo.ino
Arduino code is uploaded to the Arduino via the USB connection, disconnect the USB and install a jumper cable between 
the Arduino VIN and Shield VOUT pins. It is critical to have no power provided to the Arduino via the barrel jack while this 
jumper is installed. After the code is uploaded and the jumper is installed, 
the switch that connects the battery to the circuit 
can be toggled and the robot will execute the movement defined in the code.


## How to Run
### CV
Place the robot down within 5ft of the first arucoMarker. We do not need to worry about zero-ing the camera since the robot will align itself (by detecting the angle) with the marker after the first detection
Once the hardware is initialized, connect the Pi to a remote connection and run "final_demo.py"
On your screen, the camera view should appear, and it is ready for the Controls part.

### Controls
Plug the robot into the computer and upload the Arduino code FinalDemo.ino, and the robot will start rotating into motion by 
toggling the switch to provide power from the lithium-ion battery. The robot will navigate by rotating in pulses
Once the robot finds an ArUco marker, it will go the distance the CV code told it to and 
look at the arrows to see which way it should rotate. 

## Files
FinalDemo.ino
final_demo.py


