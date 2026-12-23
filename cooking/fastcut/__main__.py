"""Launch the native Isaac experiment in its own Python 3.11 process."""

import argparse
import json
import subprocess
from datetime import datetime
from pathlib import Path

from ..assets import OUTPUTS
from .report import check_demo, summarize


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output", type=Path, default=OUTPUTS / datetime.now().strftime("fastcut-%Y%m%d-%H%M%S")
    )
    parser.add_argument(
        "--benchmark",
        action="store_true",
        help="Run 60 parallel-path and 10 serial-path events sequentially",
    )
    parser.add_argument(
        "--finish",
        action="store_true",
        help="Validate existing raw results and prepare the video or summary",
    )
    args = parser.parse_args()
    folder = args.output.resolve()
    here = Path(__file__).resolve().parent
    if args.benchmark:
        if not args.finish:
            subprocess.run([here / "series.sh", folder], check=True)
        print(json.dumps(summarize(folder), indent=2))
    else:
        if not args.finish:
            subprocess.run([here / "launch.sh", "demo", "--output", folder], check=True)
        report = check_demo(folder)
        movie = folder / "fastcut.mp4"
        if not movie.exists():
            subprocess.run(
                [
                    "ffmpeg",
                    "-n",
                    "-loglevel",
                    "error",
                    "-framerate",
                    "24",
                    "-i",
                    folder / "frames/%05d.jpg",
                    "-c:v",
                    "libx264",
                    "-crf",
                    "17",
                    "-pix_fmt",
                    "yuv420p",
                    "-movflags",
                    "+faststart",
                    movie,
                ],
                check=True,
            )
        frames = subprocess.check_output(
            [
                "ffprobe",
                "-v",
                "error",
                "-select_streams",
                "v:0",
                "-count_frames",
                "-show_entries",
                "stream=nb_read_frames",
                "-of",
                "csv=p=0",
                movie,
            ],
            text=True,
        )
        if int(frames) != report["frames"]:
            raise ValueError("Encoded frame count mismatch")
        print(movie, report["rows"])


if __name__ == "__main__":
    main()
