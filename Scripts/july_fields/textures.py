"""Rebuild the two July color textures from their original Git LFS assets."""
from pathlib import Path

import numpy as np
from PIL import Image


LEAF = Path("Assets/GeneratedAssets/Materials/SorghumLeaves/LeafAtlas/atlas/sorghum_lsystem_leaf_variants_albedo.png")
SOIL = Path("Assets/ManualAssets/Soil/PBR/albedo.png")
LUMA = np.array([.2126, .7152, .0722], dtype=np.float32)


def soften_midrib(blade):
    rgb = blade[:, :, :3].astype(np.float32)
    height, width = rgb.shape[:2]
    brightness = rgb @ LUMA
    smoothed = np.zeros_like(brightness)
    for offset in range(-5, 6):
        smoothed += np.roll(brightness, offset, axis=1) / 11
    left = int(.34 * width)
    center = left + smoothed[:, left:int(.66 * width)].argmax(1)
    rows = np.arange(height)[:, None]
    offsets = np.arange(int(.12 * width), int(.19 * width))
    flanks = np.concatenate([rgb[rows, center[:, None] - offsets], rgb[rows, center[:, None] + offsets]], axis=1)
    tissue = np.median(flanks, axis=1)[:, None, :]
    distance = np.abs(np.arange(width)[None, :] - center[:, None]) / width
    weight = np.clip((.16 - distance) / .07, 0, 1) * np.clip((brightness - tissue @ LUMA - 18) / 75, 0, 1)
    replacement = .17 * rgb + .83 * (1.14 * tissue + 7)
    blade[:, :, :3] = np.uint8(np.rint(np.clip(rgb + (replacement - rgb) * weight[:, :, None], 0, 255)))


def rebuild(shared, project, recipe):
    with Image.open(shared / SOIL) as soil:
        channels = list(soil.split())
        for index, gain in enumerate(recipe["soil_rgb"]):
            channels[index] = channels[index].point([min(255, round(value * gain)) for value in range(256)])
        Image.merge(soil.mode, channels).save(project / SOIL, compress_level=2)

    with Image.open(shared / LEAF) as source:
        atlas = np.array(source)
    height, width = atlas.shape[:2]
    for start in range(0, height, 256):
        pixels = atlas[start:start + 256, :, :3]
        rgb = pixels.astype(np.float32)
        factor = ((rgb @ LUMA) / 120) ** (recipe["leaf_contrast"] - 1)
        pixels[:] = np.clip(np.rint(rgb * np.array(recipe["leaf_rgb"]) * factor[..., None]), 0, 255)
    for index, gain in enumerate(recipe["tile_gains"]):
        row, column = divmod(index, 3)
        tile = atlas[row * height // 3:(row + 1) * height // 3, column * width // 3:(column + 1) * width // 3]
        soften_midrib(tile[:tile.shape[0] // 2])
        tile[:, :, :3] = np.rint(np.clip(tile[:, :, :3] * gain, 0, 255)).astype(np.uint8)
    Image.fromarray(atlas).save(project / LEAF, compress_level=2)
