"""
Runs the tag: localizes continuously with the DW1000 and sends every result to the OUTPUTS set in config.py.

To record data for synthetic replay (src/synthetic_main.py):
    Replace tag.run() with tag.save_runs(n), which records n listening windows of 1 / LOCALIZATION_FREQUENCY s and
    saves them to <n>_<LOCALIZATION_FREQUENCY in Hz, rounded>_raw_datas.pkl in the working directory. For example, at 10 Hz:
        tag.save_runs(600)   # 60 s of data, saved to 600_10_raw_datas.pkl
    Then set RECORDING_PATH and RECORDING_FREQUENCY_HZ (10 here) in synthetic_main.py to replay it.
"""
from tdoa3_tag import TDOA3_Tag
from config import TAG_ID, SPI_BUS, SPI_CS, ANCHORS

def main():
    with TDOA3_Tag(id=TAG_ID, bus=SPI_BUS, cs=SPI_CS, anchors=ANCHORS) as tag:
        tag.run()
        # tag.save_runs(600)   # Instead of run(): records data for synthetic_main.py (see above)

if __name__ == "__main__":
    main()
