"""Three bounded model architectures for the common export contract."""
import torch
from torch import nn
from torch.nn import functional as F
from torchvision.models import MobileNet_V3_Small_Weights, mobilenet_v3_small


class PilotNet(nn.Module):
    def __init__(self):
        super().__init__()
        layers = []
        channels = [3, 24, 36, 48, 64, 64]
        for index in range(5):
            layers.extend([nn.Conv2d(channels[index], channels[index + 1], 5 if index < 3 else 3,
                                     stride=2 if index < 3 else 1), nn.ELU()])
        self.features = nn.Sequential(*layers)
        self.head = nn.Sequential(nn.Flatten(), nn.Linear(64 * 18, 100), nn.ELU(), nn.Dropout(0.2),
                                  nn.Linear(100, 50), nn.ELU(), nn.Linear(50, 10), nn.ELU(), nn.Linear(10, 1), nn.Tanh())

    def forward(self, value):
        return self.head(self.features(value))


class MobileNetSteering(nn.Module):
    def __init__(self, pretrained=True):
        super().__init__()
        weights = MobileNet_V3_Small_Weights.IMAGENET1K_V1 if pretrained else None
        self.features = mobilenet_v3_small(weights=weights).features
        # At 96x256 the encoder retains a 3x8 grid. Flattening this grid keeps
        # left/right position, which global pooling would discard.
        self.head = nn.Sequential(nn.Conv2d(576, 64, 1), nn.Hardswish(), nn.Flatten(),
                                  nn.Linear(64 * 3 * 8, 128), nn.Hardswish(), nn.Dropout(0.2),
                                  nn.Linear(128, 1), nn.Tanh())

    def forward(self, value):
        return self.head(self.features(value))


class LaneSegmentation(nn.Module):
    def __init__(self, pretrained=True):
        super().__init__()
        weights = MobileNet_V3_Small_Weights.IMAGENET1K_V1 if pretrained else None
        self.features = mobilenet_v3_small(weights=weights).features
        # Fuse stride-4/8/16/32 features to keep thin boundary detail.
        self.lateral4 = nn.Conv2d(16, 24, 1)
        self.lateral8 = nn.Conv2d(24, 24, 1)
        self.lateral16 = nn.Conv2d(48, 24, 1)
        self.lateral32 = nn.Conv2d(576, 24, 1)
        self.decoder = nn.Sequential(nn.Conv2d(96, 48, 3, padding=1), nn.ReLU(),
                                     nn.Conv2d(48, 24, 3, padding=1), nn.ReLU(), nn.Conv2d(24, 1, 1))

    def forward(self, value):
        original_size = value.shape[-2:]
        taps = {}
        for index, layer in enumerate(self.features):
            value = layer(value)
            if index in (1, 3, 8, 12):
                taps[index] = value
        size = taps[1].shape[-2:]
        fuse = [self.lateral4(taps[1]),
                F.interpolate(self.lateral8(taps[3]), size=size, mode="bilinear", align_corners=False),
                F.interpolate(self.lateral16(taps[8]), size=size, mode="bilinear", align_corners=False),
                F.interpolate(self.lateral32(taps[12]), size=size, mode="bilinear", align_corners=False)]
        logits = self.decoder(torch.cat(fuse, dim=1))
        return F.interpolate(logits, size=original_size, mode="bilinear", align_corners=False)


def build_model(model_name, pretrained=None):
    if model_name == "pilotnet":
        if pretrained:
            raise ValueError("PilotNet is trained from scratch; use --no-pretrained")
        return PilotNet()
    if model_name == "mobilenet_v3_small":
        return MobileNetSteering(pretrained=True if pretrained is None else pretrained)
    if model_name == "lane_segmentation":
        return LaneSegmentation(pretrained=True if pretrained is None else pretrained)
    raise ValueError("Unknown model: " + model_name)
