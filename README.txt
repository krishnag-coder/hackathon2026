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
