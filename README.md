# Final Project / Demo 3
Team 10 - EENG 350

## TEAM MEETING AGENDA AT THIS LINK:
https://mines0-my.sharepoint.com/:w:/g/personal/roya_akrami_mines_edu/IQD3sN2tfWRoQawaOW5fZ3i1AU7zyexo1oPlGrZNvjgGSHI

## What it does

This robot takes in a path of markers with the camera and the wheel encoders. Once it finds a marker it drives up to it and reads the arrow. Then it turns towards the next marker. Red on the right means the robot should turn right and green on the left means it should turn left. The marker without an arrow will be the signal for the path's end, and the rover should stop there. 
For the final demo the path will be 5-8 markers in an area that'll be about 15 by 15 feet. And each marker is an ArUco ID=0 marker. The black square is 2 inches on every side and the robot will start 2-5 feet from the first marker. And it shouldn't be facing that marker when it starts out and it will have to start by searching counter-clockwise. 
Each time the robot comes close to a marker it has to come within 1.5 feet, so that's measured from the midpoint between the wheels, and it can't skip a marker. The next marker will be placed in the direction of a 90 degree turn and it'll be less than 5 feet away after the robot reachees a marker and it turns and other visible markers should be more than 5 feet away. The goal is to complete the entire route with fewer restarts and with the least time per marker. 

## Which code we use

So there's two different folders for the arduino code: the Demo2_Beacon and the Demo3_Path. We use the pi camera code from the Demo 2 along with the arduino files in the Demo3_Path. So the camera setup is carreid over from demo 2 but the arduino will follow the full path for the final project using demo 3 code. 
And for the final demo you would just upload Demo3_Path.ino since the Demo2_Beaconn is inside of that. 


## How to run it

1. Connect the USB camera to the Pi. The I2C connections need to be Pi SDA to Arduino A4, SCL to A5, and GND to GND, which is a wiring setup that hasn't changed from previous works. 
2. Open `arduino/Demo3_Path/Demo3_Path.ino` in the Arduino IDE and upload it. 
3. On the Pi, enable I2C and install the packages in `pi/requirements.txt`
4. From the project folder, run `bash pi/install_autostart.sh` once. This starts the vision program and makes it start again when the pi boots.
5. Turn on the pi first and let the camera program start. Then reset the Arduino to begin  a new run. 

## What the Pi does

The pi takes in the marker 0 in each camera frame, and then it looks for the distance, the angle, and the arrow color. The left is a positive angle and the right is a negative. And if more than one matching marker is seen to be visible then it picks the closest one inside of the cutoff for the idstance. And the current cutoff we have is 5.5 feet which will give some room for that distance measurement error in case. 
It sends a packet to the arduino through i2c and this is done for each frame, even when we can't see a marker. The ardunio sends back its state and the number of markers that are reached. The error will be around the 5 ft path spacing. 
The pi also shows this on the lcd and saves the frame measurements in pi/logs as csv files. 

## What the Arduino does

The arduino uses the encoder and the feedback control that was created in demo 1 and this is done with a state machine for this path: 

- `WAIT`: this waits for the Pi and it also holds the position references at the robots current position
- `SEARCH`: this turns counterclockwise in 35 degree steps and it pauses to look for the first marker
- `ALIGN`: this turns to face the marker.
- `APPROACH`: this drives toward it and updates the goal from the camera, and the last 0.5 ft before the stopping point uses the encoders only
- `READ_ARROW`: this holds still and reads the arrow 
- `TURN_90`: turns toward the next part of the path and the current setting aims 14 degrees short of 90 bc the robot stops before the marker so this points it closer to the next one
- `SWEEP`: this looks around the expected direction for the next marker and then it goes back to `ALIGN` when it finds one
- `DONE`: this stops and prints the result.
- `FAULT`:this  stops if something goes wrong like if theres no progress in the encoder or running out of time or not finding the next marker

The Arduino also remembers the estimated positions of the last two markers so it can ignore markers it already passed and after reaching each marker it then clears the old vision information and arrow votes for the next part of the path

## Explaining evry file:

### Pi

- `beacon_vision.py`: this runs the camera/ detection/ I2C/ LCD /preview /CSV logging
- `beacon_detect.py`: finds the closest marker inside the cutoff and estimates the position with solvePnP and then it checks for the arrow beside it
- `vision_settings.py`: camera settings/ exposure/ marker size/ arrow colors/ LCD settings
- `quick_focal.py`: measures focal length w/ known distance and saves it in `camera_focal.json`
- `camera_focal.json`: that same saved focal length
- `arduino_link.py`: builds the vision packets and reads the aduinos state and marker count
- `fake_vision.py`: sends fake marker readings over I2C to check the link without the camera
- `install_autostart.sh`: downloads/gets rid of the vision startup service
- `requirements.txt`: the Python packages used by the Pi code

### Arduino

- `Demo3_Path.ino`: the final path state machine and the vision handling and the control loop
- `Demo3Config.h`: stopping distance/search and sweep settings/ arrow checks/ speed limits/ time limits.
- `Demo3Types.h`: the states and vision packet structure
- `RobotConfig.h`: robot geometry and control gains
- `RobotIO.h`: motor output/encoder readings/pose updates

-  `I2C_PROTOCOL.md` shwos return bytes 
