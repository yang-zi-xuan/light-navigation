# G1 #15 FTDI wiring, verified with /dev/serial/by-id on 2026-12-03.
# Shared same-user broker state is read first; no broker is auto-started.
export G1_DFQ_DRIVER_DIR="$ASTRA_ROOT/vln_demo"
export G1_DFQ_LEFT_PORT=/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBJJUCX-if02-port0
export G1_DFQ_RIGHT_PORT=/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBJJUCX-if01-port0
# Without a broker, one FC03 position-register read acquires the driver's
# existing device lock briefly. No target, force or enable register is written.
export G1_DFQ_READ_IDLE_SERIAL=1
