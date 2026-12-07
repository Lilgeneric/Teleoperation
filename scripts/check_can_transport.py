#!/usr/bin/env python3
"""Read-only SocketCAN preflight; does not open a CAN socket or start threads."""
import argparse
import sys
from nero_readonly import validate_transport

parser=argparse.ArgumentParser(description=__doc__,add_help=False)
parser.add_argument('--channel',default='can1')
args,_=parser.parse_known_args()
try:
    validate_transport(args.channel)
except Exception as error:
    print(f'CAN 启动检查失败：{error}',file=sys.stderr)
    raise SystemExit(2)
