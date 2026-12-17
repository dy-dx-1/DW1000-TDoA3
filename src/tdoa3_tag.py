import struct
import numpy as np
import time 
from collections import deque, defaultdict
from config import (
    ANCHORS,
    LOCALIZATION_FREQUENCY,
    OUTPUTS,
    SOLVER,
)
from pose import TDOA3_Pose, CycleUpdate
from outputs import make_output_controllers
import solver
from solver import SPEED_OF_LIGHT

RECORDING_DURATION = 1/LOCALIZATION_FREQUENCY # How long we listen before generating an update
HISTORY = 8        # How many messages we record per anchor before overwritting them. Testing showed lag to be up to 4 messages.
SEQ_MASK = 0x7F    # TDoA3 seq is 7 bits

MAX_ALPHA_ERROR_PPM = 150           # Guard against large alpha coefficients 
MAX_ALPHA_MEDIAN_DEVIATION_PPM = 10 # Guard against large alpha changes through time 
ALPHA_HISTORY = 8                   # How many alphas we keep in the history for the guard comparison
                                    # (Dec 2026 stationary testing showed the alpha guards never triggered, at any setting tried, so they don't really matter)
TOF_TOLERANCE_M = 1.0               # Max gap between an anchor-to-anchor TOF report and the surveyed distance. 
                                    # Calibrated in december 2026, with the current anchor offsets (up to ~0.9 m apart),
                                    # 1.0 m gave 97.6% of cycles with a pose and fewer poses >1 m off vs other settings (ex: 93.1% @0.3m )

# ANTENNA DELAY FOR ANCHORS FROM BC FIRMWARE - USED FOR TOF VALIDATION
ANTENNA_OFFSET_M = 154.6
RADIO_TICK_FREQUENCY = 499.2e6 * 128
ANTENNA_DELAY_TICKS = ANTENNA_OFFSET_M * RADIO_TICK_FREQUENCY / 299_792_458.0
DW1000_TIME_UNIT = 1 / RADIO_TICK_FREQUENCY # seconds per DW1000 clock tick (same as dw1000_spi's DW1000.TIME_UNIT)

def wrap_diff(a, b, bits:int, signed:bool=True):
    """
    Computes (a - b) with correct wraparound for a fixed-width hardware counter. Anchor clocks are capped at 32bit from BC firmware. Tag clock is 40bit based from DW1000 class.

    ARGS:
    - bits: width of the counter this value came from.
        - 32 for anything read from an anchor
        - 40 for anything read from the tag own's clock 
    - signed: whether the true result can meaningfully be negative.
        - False: use when a and b come from the SAME clock
          taken in known chronological order (e.g. two
          consecutive tx_ts values from one anchor's own broadcasts, or
          two consecutive rx values the tag recorded for the same
          anchor). The true delta is always >= 0 by construction, so we
          just need it correctly wrapped -- reinterpreting as signed
          could flip a large-but-legitimate positive delta into a
          bogus negative one.
        - True: use when a and b come from DIFFERENT clocks,
          or from the same clock but with no guarantee which is larger
          (e.g. an anchor's tx_ts vs. a remote anchor's rx-derived value;
          or the tag's rx timestamps for two different anchors). These
          deltas represent clock offsets / propagation differences and
          can legitimately go either way, so the wrapped result is
          reinterpreted as signed (values in the upper half of the
          range become negative).

    Signed results are only unambiguous when the true delta's magnitude
    is less than half the counter's range. The caller must validate that
    assumption when timestamps can be separated by longer intervals.
    """
    mask = (1 << bits) - 1
    d = ((a & mask) - (b & mask)) & mask
    if signed and d >= (1 << (bits - 1)):
        d -= 1 << bits
    return d

def unwrap_delta(raw_delta: int, reference_delta: float, bits: int) -> int:
    """Choose the modular alias closest to an independent delta estimate.

    A wrapped counter difference may have multiple valid values separated by
    its modulus. Unlike a signed ``wrap_diff``, this uses the reference estimate
    to select the right alias, including differences beyond half the counter
    range.
    """
    modulus = 1 << bits
    wraps = round((reference_delta - raw_delta) / modulus)
    return raw_delta + wraps * modulus

class TDOA3_Tag: 
    """
    A DW1000 based UWB Tag that works with Bitcraze anchors following their TDoA3 protocol. 
    Only use with a context manager for safety. 

    ARGS: 
    - id: The tag's ID 
    - bus: SPI bus for the DW1000 connection
    - cs:  SPI chip select for the DW1000 connection
    - anchors: {anchor_id: (x,y,z)} anchor positions in meters. Defaults to config.py ANCHORS.
    - outputs: Names of the output controllers that receive each cycle's result (see OUTPUTS in config.py)
    """
    def __init__(self, id, bus=0, cs=0, anchors=None, outputs=OUTPUTS): 
        # Built before the radio so an invalid output name doesn't leave the DW1000 open
        self.output_controllers = make_output_controllers(outputs, id)
        self._dw = self._open_radio(bus, cs)
        self.id = id 

        self.history = defaultdict(lambda: deque(maxlen=HISTORY))   # anchor_id -> msgs, oldest first
        self.fresh_anchors = set()                                  # anchors that got a new msg in the last batch
        self.alpha_history = defaultdict(lambda: deque(maxlen=ALPHA_HISTORY)) 

        # Anchor positions can be pre-defined in config.py to overwrite firmware values. 
        # If a position is not pre-defined, it will be populated with the firmware-defined values published by the anchor in it's messages.
        self.anchors = dict(anchors) if anchors is not None else dict(ANCHORS) # Format {anchor_id: (x,y,z)} in meters
        self.TOF_ref_anchors = {}    # Holds theoretical TOF between anchors. Used for outlier detection. {anchor_id: {other_anchor_id:TOF}}
        self.update_ref_TOFs()       # Computing TOF for all config.py anchors 
        self.position = None         # Last solved (x,y,z), used as the warm start
        # Guessing an initial position. Will serve as starting point for subsequent optimization in .run() 
        if len(self.anchors)>=1: 
            anchor_pos = np.array( [pos_tuple for pos_tuple in self.anchors.values()] )
            self.initial = np.mean(anchor_pos, axis=0) # Geometric centroid of the anchors, TDOA3 is supposed to be used in-anchor bounds 
        else: 
            self.initial = (0,0,0) # If we don't have any info, try (0,0,0).    
    
    def __enter__(self):
        return self 
    def __exit__(self, exc_type, exc_val, exc_tb):
        try:
            for controller in self.output_controllers:
                try:
                    controller.close()
                except Exception as e:
                    print(f"[ERROR] Failed to close output controller {type(controller).__name__}: {e}")
        finally:
            if self._dw is not None:
                self._dw.close()

    def _open_radio(self, bus, cs):
        """Opens the DW1000. Imported here so the module (and its computations) can be used without spidev."""
        from dw1000_spi import DW1000
        # These parameters match the default TDOA3 antenna configuration of the Bitcraze Loco Positioning Nodes 
        # The init and full SPI speed are safe parameters for running on an NVIDIA Jetson Nano 
        return DW1000(bus=bus, cs=cs, init_SPI_speed=1_000_000, full_SPI_speed=1_000_000, channel=2, PRF=64, bitrate=6, preamble_length=128, preamble_code=9, smart_tx_power=True, tx_power_settings=None)

    def update_ref_TOFs(self): 
        """
        Updates the data of TOF_ref_anchors dict in case new anchors were added. 
        This is punctually computationaly intensive and memory-innefficient, but overall is readable and 
        avoids calculating distances over and over while running the algorithm. 
        """
        # TOF_ref_anchors has shape: {anchor_id: {other_anchor_id: TOF}} where TOF is in DW1000 clock ticks 
        for anchor, pos in self.anchors.items(): 
            # If the anchor has no data on others, creating an empty dict 
            self.TOF_ref_anchors[anchor] = self.TOF_ref_anchors.get(anchor, {})
            # Compute TOF for all other anchors for which we do not have data on 
            for remote_anchor, remote_pos in self.anchors.items(): 
                if remote_anchor==anchor or remote_anchor in self.TOF_ref_anchors[anchor]: 
                    continue 
                else: 
                    tof = int((np.linalg.norm(np.array(remote_pos)-np.array(pos))/SPEED_OF_LIGHT)/DW1000_TIME_UNIT) 
                    self.TOF_ref_anchors[anchor][remote_anchor] = tof 

    def validate_measured_TOF(self, a1:int, a2:int, z_tof:int)->bool: 
        """
        Compares the reported TOF, including the firmware antenna delay, with the geometric anchor-to-anchor TOF.
        """
        tolerance_ticks = TOF_TOLERANCE_M / (SPEED_OF_LIGHT * DW1000_TIME_UNIT)
        expected_tof = self.TOF_ref_anchors[a1][a2] + ANTENNA_DELAY_TICKS
        return abs(z_tof - expected_tof) <= tolerance_ticks
    
    def run(self): 
        """
        Starts an infinite loop that runs continuous localization of the tag. 

        High level loop structure: 
        1. Gather raw packets from anchors for the duration specified by `LOCALIZATION_FREQUENCY` in `config.py` 
        2. Aggregating raw data into per anchor dict: `{anchor_id: [msg, ..., msg]}` where `msg = {seq, rx, tx, remote_data}`
        3. Computing the most TDOA pairs possible from the aggregated data 
        4. Attempting multilateration with the TDOA pairs 
        5. Publishing the cycle's CycleUpdate to every output controller

        The loop ends when listen() returns None (only a synthetic tag runs out of data).
        Output controllers are closed (flushing any buffered data) when the context manager exits.

        Poses are stamped with the host wall time at the middle of their listening window, where the packets they are
        solved from were received on average. They are published after the window and the solve, so they arrive late by
        about half a window plus processing time.
        """
        print(f"[INFO] Poses are stamped at the middle of each {RECORDING_DURATION*1000:.0f} ms listening window "
              f"(LOCALIZATION_FREQUENCY = {LOCALIZATION_FREQUENCY} Hz) and published after the solve, "
              f"~{RECORDING_DURATION*500:.0f} ms (plus processing time) after their stamp.")
        while True:
            # Gathering anchor data
            window_start_ns = time.time_ns()
            raw_data = self.listen()
            window_end_ns = time.time_ns()
            if raw_data is None:
                return # only synthetic tag returns None when it's out of data 
            # Parsing & organizing raw data into an organized format
            # Using a dict {anchor_id: deque_of_msgs[{rx, tx, remote_data}]}
            aggregated_data = self.aggregate_raw_pkts(raw_data)
            # Processing the data into TDOA-anchor pairs
            tdoa_anchor_data, ref_anchor = self.process_anchor_data(aggregated_data)
            # Calculating position
            pose = self.multilaterate(tdoa_anchor_data, ref_anchor=ref_anchor)
            update = CycleUpdate(
                stamp_ns=(window_start_ns + window_end_ns) // 2,
                n_known_anchors=len(self.anchors),
                n_aggregated=len(aggregated_data),
                n_pairs=len(tdoa_anchor_data),
                pose=pose,
            )
            # Publishing
            for controller in self.output_controllers:
                controller.publish(update)

    def listen(self)->list[tuple]|None:
        """
        Gathers raw packets from the anchors for RECORDING_DURATION seconds.
        RETURNS: [(raw_packet, local_rx_time), ...]. 
        """
        raw_data = []
        t1 = time.perf_counter()
        while (time.perf_counter()-t1)<RECORDING_DURATION:
            pkt, rx = self._dw.listen(ranging=True)
            if pkt: # rx is None if and only if pkt is None per DW1000 class methods.
                # We don't process the pkts yet to ensure we get as much info as possible
                raw_data.append((pkt, rx))
        return raw_data

    def save_runs(self, runs_to_save:int): 
        """
        For synthetic testing: saves raw RX data recorded for runs_to_save intervals of RECORDING_DURATION seconds,
        to <runs_to_save>_<LOCALIZATION_FREQUENCY rounded to int>_raw_datas.pkl (e.g. 600_10_raw_datas.pkl).
        """
        saver = [] # list of lists of raw data to save
        while True: 
            saver.append(self.listen())
            if len(saver)==runs_to_save: 
                import pickle 
                with open(f"{runs_to_save}_{round(LOCALIZATION_FREQUENCY)}_raw_datas.pkl", "wb") as file:
                    pickle.dump(saver, file)
                print(f"SAVED {len(saver)} ITEMS IN SAVER LIST. {type(saver[0])=}")
                return 
    
    def aggregate_raw_pkts(self, data:list[tuple[int, int]])->dict[int, list[dict]]:
        """
        Takes a list of received raw packets [(raw_packet, local_rx_time)] and appends them to the
        per-anchor history (last HISTORY messages, oldest first, gaps allowed).

        RETURNS:
        - {anchor_id: [msg, ..., msg]} where msg = {seq, rx, tx, remote_data}
        - self.fresh_anchors is set to the anchors that received a new message in this batch
        """
        self.fresh_anchors = set()
        for pkt, rx in data:
            try: 
                interpreted_msg = self.interpret_anchor_msg(pkt)
            except IndexError: 
                interpreted_msg = None 
                print(f"[WARNING] GOT A MALFORMED TDOA3 PACKET - CHECK YOUR ENVIRONMENT / SPI SPEEDS!. PACKET: ")
                print(pkt)
            if interpreted_msg is None:
                continue
            anchor_id, seq, tx_ts, remote_anchors, anchor_pos = interpreted_msg
            # Adding anchor_pos to our references if it doesn't exist
            if anchor_id not in self.anchors:
                if anchor_pos is None:
                    print(f"[WARNING] ANCHOR {anchor_id} DOES NOT HAVE A POSITION CONFIGURED IN THE FIRMWARE OR config.py.")
                    print("IT WILL BE IGNORED FOR ALL COMPUTATIONS. Add it's position through firmware or config.py to enable it.")
                    continue
                else: 
                    print(f"[INFO] Anchor {anchor_id} did not have a position configured in config.py, it's firmware value of {anchor_pos} will be used.")
                self.anchors[anchor_id] = (anchor_pos[0], anchor_pos[1], anchor_pos[2]) # Firmware positions are in meters
                self.update_ref_TOFs()
                # Also updating centroid again 
                anchor_pos = np.array( [pos_tuple for pos_tuple in self.anchors.values()] )
                self.initial = np.mean(anchor_pos, axis=0) 
            self.history[anchor_id].append( {'seq': seq, 'rx': rx, 'tx': tx_ts, 'remote_data': remote_anchors} )
            self.fresh_anchors.add(anchor_id)
        return {a: list(h) for a, h in self.history.items()}

    def process_anchor_data(self, aggregated_data: dict[int, list[dict]])->tuple[list[tuple], int|None]:
        """
        Computes TDOA pairs w.r.t. a single reference anchor. Every anchor with a fresh message is tried
        as reference; the one that yields the most valid pairs is used.

        RETURNS:
        - List of shape [(TDOA, ref_pos, remote_pos), ...]
        - ID of the reference anchor used, None if no pairs were found
        """
        best, best_ref = [], None
        for ref_anchor in sorted(self.fresh_anchors):
            results = self._tdoa_from_ref(aggregated_data, ref_anchor)
            if len(results) > len(best):
                best, best_ref = results, ref_anchor
        return best, best_ref

    def _tdoa_from_ref(self, aggregated_data, ref_anchor):
        results = []
        ref_data = aggregated_data[ref_anchor]
        # Need 2 fresh consecutive messages from the ref_anchor to establish alpha 
        if len(ref_data) < 2: 
            return results
        prev, cur = ref_data[-2], ref_data[-1]
        if (cur['seq'] - prev['seq']) & SEQ_MASK != 1:
            return results      # missed a packet in between -> clock ratio span too long to trust
        # Computing alpha (clock correction coefficient from ref_anchor -> tag ticks) 
        delta_tx_prime = wrap_diff(cur['tx'], prev['tx'], bits=32, signed=False)
        delta_rx_prime = wrap_diff(cur['rx'], prev['rx'], bits=40, signed=False)
        try:
            alpha = delta_rx_prime / delta_tx_prime  
        except ZeroDivisionError:
            return results
        # Reject if alpha is too big 
        if abs(alpha - 1) > MAX_ALPHA_ERROR_PPM * 1e-6:
            return results
        recent_alphas = self.alpha_history[ref_anchor]
        # Reject if alpha changed too much recently 
        if (
            len(recent_alphas) >= 3
            and abs(alpha - np.median(recent_alphas))
            > MAX_ALPHA_MEDIAN_DEVIATION_PPM * 1e-6
        ):
            return results
        recent_alphas.append(alpha)
        # Computing TDOA with respect to each remote anchor in the reference anchor's received messages 
        for remote_anchor, (r_seq, r_rx, r_tof) in cur['remote_data'].items():
            if remote_anchor not in aggregated_data:
                continue
            if r_tof is None:
                continue
            # The tag must have independently heard the exact packet the ref reported (same SEQ)
            remote_msg = next((m for m in aggregated_data[remote_anchor] if m['seq'] == r_seq), None)
            if remote_msg is None:
                continue
            if not self.validate_measured_TOF(ref_anchor, remote_anchor, r_tof):
                continue
            remote_tx = wrap_diff(r_rx, r_tof, bits=32, signed=False)
            delta_tx_unsigned = wrap_diff(cur["tx"], remote_tx, bits=32, signed=False)
            delta_rx = wrap_diff(cur['rx'], remote_msg['rx'], bits=40, signed=True)
            delta_tx = unwrap_delta(
                delta_tx_unsigned,
                delta_rx / alpha,
                bits=32,
            )
            # Distance between anchors can never be > than distance passing through tag
            tdoa_ticks = delta_rx - alpha * delta_tx
            if abs(tdoa_ticks) > self.TOF_ref_anchors[ref_anchor][remote_anchor]:
                continue
            TDoA = tdoa_ticks * DW1000_TIME_UNIT
            results.append((TDoA, self.anchors[ref_anchor], self.anchors[remote_anchor]))
        return results

    @staticmethod
    def interpret_anchor_msg(msg:list[int])->tuple[int, int, int, dict, tuple|None]:
        """
        Takes a raw intercepted message between anchors and extracts the info we need from it. 

        RETURNS: 
        - anchor_id: ID of the anchor that sent the message
        - seq:       SEQ of the transaction 
        - tx_ts:     Transmit timestamp of the message in 32-bit based DW1000 ticks
        - remote_anchors: dict of shape {remoteAnchorIds: (seq, rx_ts, r_tof)} rx (32-bit based) and tof (16bit) in ticks 
        - anchor_pos: (x,y,z) position of the anchor or None 

        INFO: 
        Anchors communicate between themselves following the Bitcraze TDOA3 protocol.
        Messages have the following format: BC_HEADER + TDOA3 Header + TDOA3 Info + Anchor Position 
        NOTE: I am writing the default bytes in MSB order for readibility, but they are transmitted LSB order 
        BC_HEADER = 0xDC41 + 0x00 + 0x0000 + 0xBCCF0000000000FF + 0xBCCF{6 bytes source ID} 
        TDOA3_HEADER = 0x30 + {SEQ(1byte)} + {4 bytes tx timestamp} + {0x0 to 0x8 remoteCount} 
        TDOA3_INFO = remoteCount * [{1 byte remoteAnchorID} + {1bit hasDistance+7bits seq} + {4 bytes rx timestamp} + {0||2 bytes distance}]
        ANCHOR_POS = If available, last 14 bytes (0xF0 for LPP short + 0x01 for anchor pos + 4bytes x 3 floats for the actual position data) 
        """
        BC_TDOA3_DEST_HEADER = [0x41, 0xdc, 0x0,  0x0, 0x0, 0xff, 0x0, 0x0, 0x0, 0x0, 0x0, 0xcf, 0xbc] 
        ALTERNATIVE_TDOA3_DEST_HEADER = [0x0, 0x0] + BC_TDOA3_DEST_HEADER[2:] # NOTE: for anchors on old firmware! 
        # Checking if the message has the expected header (BC format and general broadcast to 0xFF + TDOA3 header 0x30) 
        if (msg[:13] != BC_TDOA3_DEST_HEADER and msg[:13] != ALTERNATIVE_TDOA3_DEST_HEADER) or msg[21] != 0x30: 
            return 
        ## Extracting important info from message 
        # Source anchor ID 
        anchor_id = int.from_bytes(bytes(msg[13:19]), byteorder='little') 
        # SEQ 
        seq = msg[22] 
        # TX Timestamp
        tx_ts = int.from_bytes(bytes(msg[23:27]), 'little') 
        # remoteCount 
        n_other_anchors = msg[27]
        # Processing remote anchors data if they are present
        remote_anchors = {} # {id: (seq, rx_ts, r_tof)}
        if n_other_anchors!=0: 
            start_idx = 28 
            for _ in range(n_other_anchors): 
                id_idx = start_idx 
                r_id = msg[id_idx]
                has_dist = msg[id_idx+1]>>7
                r_seq    = msg[id_idx+1]&SEQ_MASK
                rx_ts    = int.from_bytes(bytes(msg[id_idx+2:id_idx+6]), 'little') 
                r_tof    = int.from_bytes(bytes(msg[id_idx+6:id_idx+8]), 'little') if has_dist else None # NOTE tof is in radio ticks

                remote_anchors[r_id] = (r_seq, rx_ts, r_tof)
                start_idx += 6 + (2 if has_dist else 0) # next anchor index will depend on if this info had a distance
        # Source anchor position if available. Since it's position depends on remoteAnchors, we index from the end 
        anchor_pos_packet = msg[-14:] 
        anchor_pos = None 
        if anchor_pos_packet[0:2] == [0xF0, 0x01]: # Expected header for a LPP short packet with anchor position 
            anchor_pos = struct.unpack('<fff', bytes(anchor_pos_packet[2:]))

        return anchor_id, seq, tx_ts, remote_anchors, anchor_pos  

    def multilaterate(self, tdoa_data:list[tuple], ref_anchor:int|None=None)->TDOA3_Pose|None:
        """
        Thin wrapper around solver.multilaterate(). Automatically updates the "position" attribute.\n
        Returns the estimated TDOA3_Pose, or None if no position could be solved.
        """
        # NOTE: always starting solver at anchor centroid (which is updated when we see more anchors) 
        # because using the last estimated position is less-safe  with potentially noisy solves. 
        # Since TDOA systems are normally used inside the confines of the anchors, anyways the centroid is an OK approximation
        # and from my testing (as of 19nov 2026), we don't lose anything. 
        pose = solver.multilaterate(tdoa_data, self.initial, ref_anchor=ref_anchor, mode_2d=SOLVER["mode_2d"],
                                    antenna_height_m=SOLVER["antenna_height_m"],
                                    max_residual_rms_m=SOLVER["max_residual_rms_m"])
        if pose is not None:
            self.position = pose.position
        return pose