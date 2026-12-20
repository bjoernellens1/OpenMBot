"""Latitude bands for native gym-ball grip experiments and replay visuals."""

import numpy as np


GYM_BALL_RINGS = 24
TEXTURE_NAME = "gym_ball_ribs"


def band_profile(axis_alignment):
    """Return +1 at a rib crest and -1 between the ribs."""
    colatitude = np.arccos(np.clip(axis_alignment, -1.0, 1.0))
    return np.cos(2 * GYM_BALL_RINGS * colatitude)


def paint_bands(model):
    """Color the sphere texture from the same latitude profile as its grip."""
    texture = model.texture(TEXTURE_NAME).id
    address = model.tex_adr[texture]
    height, width = model.tex_height[texture], model.tex_width[texture]
    angle = np.pi * (np.arange(height) + 0.5) / height
    profile = band_profile(np.cos(angle))
    base = np.array((210.0, 106.0, 35.0))
    shade = 0.8 + 0.20 * profile + 0.30 * np.maximum(profile, 0.0) ** 8
    colors = np.clip(shade[:, None, None] * base, 0, 255).astype(np.uint8)
    model.tex_data[address : address + height * width * 3].reshape(height, width, 3)[
        :
    ] = colors


class RibbedGrip:
    """Vary local sliding friction as the sphere's latitude bands meet each surface."""

    def __init__(self, trial, variation):
        model = trial.model
        self.trial = trial
        self.variation = variation
        self.pair_rows = np.flatnonzero(
            (model.pair_geom1 == trial.ball_geom)
            | (model.pair_geom2 == trial.ball_geom)
        )
        self.row_by_pair = {
            tuple(sorted((model.pair_geom1[index], model.pair_geom2[index]))): row
            for row, index in enumerate(self.pair_rows)
        }
        self.sliding = model.pair_friction[self.pair_rows, :2].copy()

    def update(self):
        """Set friction for the next shield tick from the current contact normals."""
        trial = self.trial
        axis = trial.data.xmat[trial.sphere].reshape(3, 3)[:, 2]
        totals = np.zeros(len(self.pair_rows))
        counts = np.zeros_like(totals)
        for contact in trial.data.contact:
            row = self.row_by_pair.get(tuple(sorted(contact.geom)))
            if row is not None:
                totals[row] += contact.frame[:3] @ axis
                counts[row] += 1
        # A newly arriving pair uses its base grip until its first detected contact.
        bands = np.where(counts > 0, band_profile(totals / np.maximum(1, counts)), 0.0)
        trial.model.pair_friction[self.pair_rows, :2] = self.sliding * (
            1.0 + self.variation * bands[:, None]
        )
