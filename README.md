# SDRPlay FM Demo
A simple python program to debug SDRPlayAPI issues on a Mac.

## What you need

- An SDRplay radio (RSP1, RSP1A, RSP1B, RSP2, RSPduo, RSPdx, or RSPdxR2)
- An antenna connected to it
- SDRplay API 3.15 installed
- Python 3.10 or newer

## Install the SDRplay API first

Download it here: https://sdrplay.com/hardware-api/

Pick your operating system (macOS) and install version 3.15. Run the installer, then
come back.

## Install SDRPlayFMDemo 

```bash
python3 -m venv venv
source venv/bin/activate
pip install numpy sounddevice scipy  
```

## Quick Start

```
python3 rsp1b_fm_demo.py --debug --freq 105.1e6 --seconds 3600
```
