from time import monotonic


def check_nano_status(port_name):
    """Ask the USB-only serial probe for a reply or raise RuntimeError."""
    try:
        import serial
    except ImportError as error:
        raise RuntimeError(
            "Nano status requires pyserial. Install it with python3 -m pip install pyserial."
        ) from error

    try:
        connection = serial.Serial(baudrate=115200, timeout=0.25, write_timeout=0.25)
        connection.port = port_name
        # Some drivers may still pulse the reset lines on open. Run this
        # with the USB-only serial probe sketch loaded.
        connection.dtr = False
        connection.rts = False
        with connection:
            deadline = monotonic() + 5
            while monotonic() < deadline:
                connection.write(b"?")
                if connection.readline().strip() == b"NANO_STATUS_OK":
                    return
    except serial.SerialException as error:
        raise RuntimeError(f"Could not communicate with {port_name}: {error}") from error

    raise RuntimeError(f"No Nano status reply on {port_name}. Check the port and upload serialProbe.ino.")
