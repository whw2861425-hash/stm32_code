"""Pure counter-based diagnosis; never opens a probe or serial port."""


def classify_link(delta):
    """Return a bounded conclusion; MCU counters cannot prove PC reception."""
    if delta.get('g_uart1_rx_bytes', 0) <= 0:
        if delta.get('g_uart1_rx_errors', 0) > 0:
            return ('RX_RECOVERY_ERROR',
                    'No counted RX bytes and rising errors: inspect HAL RxState, '
                    'DMA state/EN/NDTR and DMAR; wiring is not established as the cause.')
        return ('RX_UNDETERMINED',
                'No counted RX bytes: no traffic, wiring/baud or stalled sampling '
                'remain possible; inspect peripheral/DMA state before assigning a cause.')
    if delta.get('parser_frames', 0) <= 0:
        return ('PROTOCOL_INCOMPLETE',
                'RX bytes counted but no complete frame: inspect CRC/length/header '
                'and stream gap/timeout counters.')
    if delta.get('g_rpi_accepted', 0) <= 0:
        return ('COMMAND_REJECTED',
                'Frames parsed without accepted commands: inspect mode, motor faults '
                'and command ownership; this does not establish a wiring failure.')
    return ('MCU_RX_ACCEPTED',
            'MCU accepted commands; this does not prove TX delivery or PC reception. '
            'Inspect TX submission/completion counters and captured PC state frames separately.')
