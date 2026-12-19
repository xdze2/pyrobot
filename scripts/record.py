"""Record a drive on the robot, while you drive it from the web page.

    uv run python scripts/record.py NAME [--url ws://robot.local:8000/ws]

Pause about 1 s at each stop. The file stays on the robot; the command to
copy it is printed at the end.
"""

import argparse
import asyncio
import json

import websockets


async def record(url: str, name: str) -> dict:
    async with websockets.connect(url, max_size=None) as ws:
        saved = asyncio.get_running_loop().create_future()

        async def reader():  # also drains the video and the map
            async for m in ws:
                if isinstance(m, str) and (d := json.loads(m))["type"] == "record_saved":
                    saved.set_result(d)

        task = asyncio.create_task(reader())
        await ws.send(json.dumps({"type": "record_start", "name": name}))
        await asyncio.to_thread(input, "Recording. Drive, then press Enter to stop. ")
        await ws.send(json.dumps({"type": "record_stop"}))
        result = await asyncio.wait_for(saved, 10)
        task.cancel()
        return result


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("--url", default="ws://robot.local:8000/ws")
    args = p.parse_args()
    result = asyncio.run(record(args.url, args.name))
    print(f"{result['rows']} rows saved on the robot. To copy it here:")
    print(f"  scp robot@robot.local:{result['path']} .")


if __name__ == "__main__":
    main()
