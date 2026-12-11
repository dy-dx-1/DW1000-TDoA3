"""
Same as main.py, but replays a recording made with TDOA3_Tag.save_runs() instead of listening with the DW1000.
No radio is needed: SyntheticTag runs the real tag's processing and outputs on the recorded batches.
See main.py for how to make a recording.

Run from the repository root: python src/synthetic_main.py
"""
from tdoa3_tag_synthetic import SyntheticTag
from config import TAG_ID, ANCHORS, OUTPUTS

################################## REPLAY CONFIGURATION ##################################
RECORDING_PATH = "600_10_raw_datas.pkl"   # Recording from TDOA3_Tag.save_runs(), named <n windows>_<frequency Hz>_raw_datas.pkl
RECORDING_FREQUENCY_HZ = 10               # Frequency from the file name, to replay at the recorded pace (one window every
                                          # 1 / RECORDING_FREQUENCY_HZ s). None replays as fast as possible
REPLAY_OUTPUTS = OUTPUTS                  # Outputs to send the replayed poses to, defaults to OUTPUTS in config.py

def main():
    realtime_period_s = 1 / RECORDING_FREQUENCY_HZ if RECORDING_FREQUENCY_HZ else None
    with SyntheticTag(RECORDING_PATH, realtime_period_s=realtime_period_s,
                      id=TAG_ID, anchors=ANCHORS, outputs=REPLAY_OUTPUTS) as tag:
        tag.run()   # Returns once every recorded window has been replayed

if __name__ == "__main__":
    main()
