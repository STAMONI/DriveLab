import audioop
from typing import Any, Optional


PCM_WIDTH = 2


class Pcm16Resampler:
    def __init__(self, input_rate: int, output_rate: int, channels: int = 1):
        self.input_rate = input_rate
        self.output_rate = output_rate
        self.channels = channels
        self.state: Optional[Any] = None

    def process(self, data: bytes) -> bytes:
        if not data or self.input_rate == self.output_rate:
            return data

        converted, self.state = audioop.ratecv(
            data,
            PCM_WIDTH,
            self.channels,
            self.input_rate,
            self.output_rate,
            self.state,
        )
        return converted
