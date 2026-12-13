"""Stands in front of GR00T's server on the GPU machine: takes JPEGs from the laptop, hands the model raw images.

Two raw 640x480 images are 1.8 MB per question, far too slow over the event Wi-Fi. As JPEGs they are about 0.1 MB.
Started by scripts/serve.sh. Listens on 127.0.0.1:5557 (the laptop comes in through the SSH tunnel), asks 5556.
"""

import sys

import cv2
import msgpack
import msgpack_numpy
import numpy as np
import zmq

LISTEN, MODEL = (sys.argv[1:] + ["5557", "5556"][len(sys.argv) - 1 :])[:2]
TIMEOUT_MS = 60000


def unpacked(request):
    """The request with every {"jpeg": ...} turned into the array the model expects: (1, 1, height, width, 3), RGB."""
    video = request.get("data", {}).get("observation", {}).get("video", {})
    for name, image in video.items():
        if isinstance(image, dict) and "jpeg" in image:
            array = cv2.imdecode(np.frombuffer(image["jpeg"], np.uint8), cv2.IMREAD_COLOR)
            video[name] = msgpack_numpy.encode(np.ascontiguousarray(array[:, :, ::-1])[None, None])
    return request


def main():
    context = zmq.Context.instance()
    laptop = context.socket(zmq.REP)
    laptop.bind(f"tcp://127.0.0.1:{LISTEN}")
    model = None
    print(f"JPEG relay: {LISTEN} -> {MODEL}", flush=True)
    while True:
        message = laptop.recv()
        try:
            request = msgpack.unpackb(message, raw=False)
            if request.get("endpoint") == "takes_jpeg":
                laptop.send(msgpack.packb({"takes_jpeg": True}))
                continue
            if model is None:
                model = context.socket(zmq.REQ)
                model.setsockopt(zmq.LINGER, 0)
                model.setsockopt(zmq.RCVTIMEO, TIMEOUT_MS)
                model.connect(f"tcp://127.0.0.1:{MODEL}")
            model.send(msgpack.packb(unpacked(request)))
            answer = model.recv()
        except Exception as error:  # the laptop must get an answer, whatever happens
            answer = msgpack.packb({"error": f"relay: {type(error).__name__}: {error}"})
            if model is not None:
                model.close()
                model = None
        laptop.send(answer)


if __name__ == "__main__":
    main()
