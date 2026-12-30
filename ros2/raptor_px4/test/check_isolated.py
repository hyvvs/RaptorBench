"""Check an installed bridge on an isolated Linux test host without any PX4 peer.

Never run beside an agent, an aircraft, or a PX4 simulation in domain 92.
No commands are written to the inherited channel. This exercises the missing
peer stop, without demonstrating operational DDS transport or discovery.
"""
import argparse
import os
from pathlib import Path
import socket
import subprocess
import sys


def check(binary):
    env=dict(os.environ, ROS_DOMAIN_ID='92', ROS_LOCALHOST_ONLY='1',
             RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    binary=str(Path(binary).resolve(strict=True))
    invalid=subprocess.run([binary],env=env,capture_output=True,timeout=5)
    if invalid.returncode!=2 or b'Unix SEQPACKET' not in invalid.stderr:
        raise RuntimeError("The bridge did not reject invalid arguments as expected.")
    print("Rejected missing channel.")
    host,child=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
    with host,child:
        probe=subprocess.run([binary,str(child.fileno()),'7','runway'],env=env,
                             pass_fds=(child.fileno(),),capture_output=True,timeout=25)
        child.close()
        host.settimeout(1)
        message=host.recv(256)
        if probe.stderr or probe.stdout:
            print((probe.stderr+probe.stdout).decode(errors='replace'),file=sys.stderr)
        if probe.returncode!=1 or message!=b'STOP no_unique_px4' or host.recv(256):
            raise RuntimeError("Expected only the missing-PX4 stop and exit status 1.")
    print("Received STOP no_unique_px4. No live DDS peer was tested.")


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('binary',type=Path)
    check(parser.parse_args().binary)
