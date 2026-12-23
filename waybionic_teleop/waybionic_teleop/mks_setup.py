"""
Set up the arm's MKS drives on the bench: find them, give each its CAN ID, set the bit rate.

The drives ship as CAN ID 1 at 500 kbit/s. Connect one drive at a time to give it the CAN ID
in arm_drives.yaml, then move every drive to the bus bit rate and check they all answer:

    ros2 run waybionic_teleop mks_setup --channel /dev/cu.usbmodem1101 scan
    ros2 run waybionic_teleop mks_setup --channel /dev/cu.usbmodem1101 read-error 3
    ros2 run waybionic_teleop mks_setup --channel /dev/cu.usbmodem1101 set-id 1 3
    ros2 run waybionic_teleop mks_setup --channel /dev/cu.usbmodem1101 set-bitrate 3 1000000
    ros2 run waybionic_teleop mks_setup --channel /dev/cu.usbmodem1101 --bitrate 1000000 scan

The drives' screens (CanID and CanRate) do the same. Stop the ground station's drive node
first: two programs on one carrier would answer each other's frames.
"""

import argparse
import time

from waybionic_teleop import carrier, mks_can


def open_bus(interface, channel, bitrate, tty_baudrate):
    """Open the carrier (slcan) or another python-can interface."""
    if interface == 'slcan':
        from waybionic_teleop.slcan_bus import SlcanBus
        return SlcanBus(channel, bitrate, tty_baudrate)
    from waybionic_teleop.can_bus import CanBus
    return CanBus(interface, channel, bitrate)


def reserved_ids(bus):
    """Return the CAN IDs the interface itself uses, which no drive can answer from."""
    return getattr(bus, 'reserved_ids', frozenset())


def request(bus, can_id, data, code, answer_ids=None, timeout=0.2):
    """Send a frame; return the arguments of the reply with this code, or None."""
    answer_ids = answer_ids or {can_id}
    sent = (can_id, bytes(data))
    bus.send(*sent)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        bus.step(0.0)
        frame = bus.receive()
        if not getattr(bus, 'connected', True):
            raise SystemExit(f'Lost the carrier: {bus.problem}')
        # The carrier refuses a frame while its CAN controller is busy.
        if hasattr(bus, 'take_refused') and sent in bus.take_refused():
            bus.send(*sent)
        if frame is None:
            time.sleep(0.002)
            continue
        reply_id, reply = frame
        if reply_id in reserved_ids(bus):
            continue
        try:
            reply_code, arguments = mks_can.parse(reply_id, reply)
        except ValueError as error:
            if reply_id in answer_ids:
                raise SystemExit(str(error)) from error
            continue
        if reply_id in answer_ids and reply_code == code:
            return arguments
    return None


def scan(bus, ids):
    """Return {CAN ID: encoder count} for the drives that answer."""
    found = {}
    for can_id in ids:
        arguments = request(bus, can_id, mks_can.read_encoder(can_id), mks_can.READ_ENCODER)
        if arguments is not None:
            found[can_id] = mks_can.encoder_value(arguments)
    return found


def read_error(bus, can_id):
    """Read signed position error without changing the drive's configuration or motion."""
    arguments = request(
        bus, can_id, mks_can.read_position_error(can_id), mks_can.READ_POSITION_ERROR)
    if arguments is None:
        raise SystemExit(f'CAN ID {can_id} did not report its position error (39h)')
    try:
        return mks_can.position_error_value(arguments)
    except ValueError as error:
        raise SystemExit(f'CAN ID {can_id}: {error}') from error


def set_id(bus, old, new):
    """Give the drive at old the CAN ID new; return a message, or raise SystemExit."""
    if old == new:
        raise SystemExit(f'the drive already has CAN ID {new}')
    reserved = sorted({old, new} & reserved_ids(bus))
    if reserved:
        raise SystemExit(f"CAN ID {reserved[0]} is reserved for the carrier's status; "
                         'no drive can answer from it through the carrier')
    if scan(bus, [new]):
        raise SystemExit(f'CAN ID {new} is taken; connect only the drive to change')
    if not scan(bus, [old]):
        raise SystemExit(f'no drive answers on CAN ID {old}')
    status = request(bus, old, mks_can.set_can_id(old, new), mks_can.SET_CAN_ID, {old, new})
    if status != b'\x01' or not scan(bus, [new]):
        raise SystemExit(f'the drive did not take CAN ID {new}')
    return f'The drive on CAN ID {old} now answers on {new}'


def set_bitrate(bus, can_id, bitrate):
    """Switch one drive's CAN bit rate; return a message, or raise SystemExit."""
    status = request(bus, can_id, mks_can.set_bitrate(can_id, bitrate), mks_can.SET_BITRATE)
    if status != b'\x01':
        raise SystemExit(f'CAN ID {can_id} did not confirm the new bit rate')
    return (f'CAN ID {can_id} now runs at {bitrate} bit/s. Once every drive is switched, '
            f'unplug and replug the carrier (it keeps its first bit rate until reset), then '
            f'scan with --bitrate {bitrate}')


def send_confirmed(bus, can_id, data, attempts=5, timeout=0.2):
    """
    Send a frame until the interface takes it; return False if it never does.

    The carrier answers BELL to a frame it refuses after send() has returned True, so wait for
    its answer, and send a refused frame again.
    """
    frame = (can_id, bytes(data))
    for _ in range(attempts):
        if bus.send(*frame):
            if not hasattr(bus, 'take_refused'):
                return True
            deadline = time.monotonic() + timeout
            while bus.unanswered and time.monotonic() < deadline:
                if bus.receive() is None:
                    time.sleep(0.002)
            # A lost link drops its unanswered lines, which is no answer at all.
            if (bus.connected and not bus.unanswered
                    and frame not in bus.take_refused()):
                return True
        bus.step(0.0)
        time.sleep(0.01)
    return False


def wait_for_carrier(bus, seconds=3.0):
    """Give a carrier that resets when its port opens time to boot; True once it reports."""
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        bus.step(0.0)
        frame = bus.receive()
        if frame is not None and frame[0] == carrier.STATUS_ID:
            return True
        if frame is None:
            time.sleep(0.01)
    return False


def drive_id(text):
    """Return a CAN ID a drive can have; 0 is the broadcast address every drive obeys."""
    can_id = int(text)
    if not 1 <= can_id <= 0x7FF:
        raise argparse.ArgumentTypeError(f'{can_id} is not a drive CAN ID from 1 to 2047')
    return can_id


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('--interface', default='slcan',
                        help='slcan for the WayBionic carrier, or a python-can interface')
    parser.add_argument('--channel', required=True,
                        help='for example /dev/cu.usbmodem1101, COM5 or can0')
    parser.add_argument('--bitrate', type=int, default=500000, choices=sorted(mks_can.BITRATES),
                        help="the drives' present CAN bit rate (they ship at 500000)")
    parser.add_argument('--tty-baudrate', type=int, default=1000000,
                        help="the carrier's USB serial speed")
    commands = parser.add_subparsers(dest='command', required=True)
    scan_command = commands.add_parser('scan', help='list the drives that answer')
    scan_command.add_argument('--ids', type=drive_id, nargs='+', default=list(range(1, 17)))
    error_command = commands.add_parser(
        'read-error', help='read signed motor position error (39h); does not move the motor')
    error_command.add_argument('can_id', type=drive_id)
    id_command = commands.add_parser('set-id', help='give one drive a new CAN ID')
    id_command.add_argument('old', type=drive_id)
    id_command.add_argument('new', type=drive_id)
    rate_command = commands.add_parser('set-bitrate', help="change one drive's CAN bit rate")
    rate_command.add_argument('can_id', type=drive_id)
    rate_command.add_argument('rate', type=int, choices=sorted(mks_can.BITRATES))
    commands.add_parser('stop', help='stop every drive at once (F7h to broadcast ID 0); give '
                        "the drives' --bitrate")
    args = parser.parse_args(argv)
    if args.interface == 'slcan' and getattr(args, 'can_id', None) == carrier.STATUS_ID:
        parser.error(f"CAN ID {carrier.STATUS_ID} is reserved for the carrier's status; "
                     'no drive can answer from it through the carrier')

    bus = open_bus(args.interface, args.channel, args.bitrate, args.tty_baudrate)
    try:
        if args.interface == 'slcan' and not wait_for_carrier(bus):
            print('No status from the carrier; is carrier_bridge flashed? Trying anyway.')
        if args.command == 'scan':
            found = scan(bus, args.ids)
            for can_id, count in found.items():
                print(f'CAN ID {can_id}: encoder {count / mks_can.COUNTS_PER_REV:+.3f} turns')
            if not found:
                raise SystemExit(f'No drive answered at {args.bitrate} bit/s')
        elif args.command == 'set-id':
            print(set_id(bus, args.old, args.new))
        elif args.command == 'set-bitrate':
            print(set_bitrate(bus, args.can_id, args.rate))
        elif args.command == 'read-error':
            error = read_error(bus, args.can_id)
            degrees = error * 360.0 / mks_can.ERROR_COUNTS_PER_REV
            print(f'CAN ID {args.can_id}: position error {degrees:+.6f} motor deg '
                  f'({error:+d} error counts)')
        else:
            stop = mks_can.emergency_stop(mks_can.BROADCAST_ID)
            if not send_confirmed(bus, mks_can.BROADCAST_ID, stop):
                raise SystemExit('The emergency stop did not go out; press the E-stop')
            # Drives never answer a broadcast, so this is as far as it can be confirmed.
            print(f'The carrier took the emergency stop for every drive at {args.bitrate} bit/s')
    finally:
        bus.shutdown()


if __name__ == '__main__':
    main()
