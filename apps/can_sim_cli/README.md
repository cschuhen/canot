# `can_sim_cli`

Standalone Linux SocketCAN traffic generator backed by `console_core::CanSimEngine`, supporting both **Boat NMEA2000** (including Fast-Packet PGNs `127489` and `129029`) and **Battery Monitor** (`PGN 0x00CB00`) modes.

## Virtual CAN Setup (`vcan0`)

```sh
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set up vcan0
```

## Usage

```sh
# Boat NMEA2000 mode (default)
cargo run -- --iface vcan0 --mode boat

# Battery Monitor mode (also listens for charge-reset frames)
cargo run -- --iface vcan0 --mode battery --rate-hz 10
```
