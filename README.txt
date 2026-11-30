Krishna start doing your work.

Tic-tac-toe board preview

Install OpenCV and NumPy with python -m pip install opencv-python numpy.
For HEIC images, including the sample photos with a .jpg extension, also install
pillow-heif with python -m pip install pillow-heif.

Run python main.py for the USB webcam. Use --camera 0 to select a different
camera. The webcam image is rotated 180 degrees for the existing mount.

Run python main.py --image testImages/testImage3.jpg to preview a saved photo.
The green square marks the move selected by minimax. The terminal prints its
row and column in preview order. Press Space to accept the current layout
or Esc to close the preview.

For robot turns, upload the updated arudinoNano/panTilt/panTilt.ino to the
Nano connected to the PCA9685. It uses the Adafruit PWM Servo Driver
Library. Channel 0 is pan, channel 1 is tilt, and channel 2 presses the
button. Pan and tilt travel stays within the bench sketch's 287 to 327
tick range. The actuator linkage assumes 307 ticks is its retracted position.

Install pyserial with python -m pip install pyserial, close Arduino Serial
Monitor, and run python main.py --aim-port COM4. With the preview focused,
tap Space once to play the green square. The mount aligns the square with
the white cross, waits for a stable reading, then gradually presses and
retracts once. If the square shifts out of alignment during the press,
the actuator retracts and the camera waits for a clear view again. An
interrupted press is checked before taking another turn.
The preview stays open for the next turn. Esc closes the preview. The
mount searches its travel range when it starts without a board in view.
During aiming, it corrects the servo directions using camera feedback and
backs out of a step if it loses the board. The turn stays pending while it
searches or waits. It resumes on the same board layout without another
Space press.

The default channel 2 stroke is 307 to 327 ticks and back to 307. It goes
opposite the first stroke of the bench sweep. Use --invert-press to switch
the stroke to 287 ticks if the linkage requires it. The --invert-pan and
--invert-tilt options reverse the starting direction for that axis.

X goes first by default. For a staged position, supply the player to move,
for example python main.py --image testImages/testImage.jpg --turn O.
Finished games have no recommended square.

The detector finds the centers of the four tape dividers and uses their
crossings to straighten the board. It tracks the dividers in nearby frames,
holds the overlay through brief interruptions, and requires three agreeing
readings within five frames before changing a cell. The image mode reads
the photo once and displays its result immediately.

For the separate USB-only Nano status check, run
python main.py --nano-status COM3 with the serialProbe sketch loaded.

==========================================================================
COMPETITION MODE (rules checklist)
==========================================================================

1. Upload arudinoNano/panTilt/panTilt.ino (firmware version 5). Older
   sketches are refused because they lack SAFE and HOME.
2. Edit config.json (the only file the rules let us change at calibration):
     turn                 Our side this game, "X" or "O". REQUIRED. The
                          first move alternates each game, so change it
                          (or pass --turn) before every game.
     gun_above_camera_cm  Barrel height above the camera lens (4 in = 10.2).
                          The camera aims this far BELOW the square's
                          center so the dart lands on the center. The red
                          dot in the preview shows the camera aim point.
     aim_offset_cm_x/_y   Fine trim from test shots, in cm on the board.
                          Dart hit 3 cm left of center -> aim_offset_cm_x 3.
                          Dart hit 2 cm high -> aim_offset_cm_y 2.
     safe_pan/safe_tilt   Servo ticks (205-410) for the safe pose, pointing
                          at the floor. CHECK which tilt direction is down
                          on your mount before the first match.
3. Run:  python main.py --aim-port COM4
   The turret goes to the safe pose and waits. Nothing moves until the
   turn button (Space, preview window focused) is pressed.

Turn behaviour
- One Space press starts the turn. The press is remembered: if the board
  is not readable yet, the turret keeps trying. Never press twice.
- Extra presses during a turn, and for 5 s after it, are ignored.
- If a square stays unreadable (?) for 15 s, it is treated as taken and the
  best readable square is played instead of timing out.
- Aiming that fails before the trigger moves is retried. A trigger press
  that was interrupted is never repeated (a second dart voids the turn).
- At 55 s the turret stops trying so it can never fire late.

Safety
- Safe pose on start-up, on Esc, on Ctrl+C, on any error and when the
  camera disconnects. The program then stops.
- The emergency stop switch that cuts blaster power is hardware and must
  be wired separately.

Logs
- Every turn is appended to logs/turns-YYYYMMDD.csv: side, board seen,
  square chosen (1-9), seconds from button to fire, attempts, and result
  (FIRED, PRESS_INTERRUPTED, TIMEOUT, CAMERA_LOST). Commit these after
  the tournament; the rules require them.
