import sys
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parents[1]          # human_ref/
sys.path.insert(0, str(HERE))
from load_ethucy import ANNOT_DT, SCENES, load_all  # noqa: E402

RAW = HERE / "raw/OpenTraj/datasets"
pytestmark = pytest.mark.skipif(not RAW.exists(), reason="OpenTraj not cloned")


@pytest.fixture(scope="module")
def df():
    return load_all(RAW)


def test_columns_and_scenes(df):
    assert list(df.columns) == ["scene", "person", "t", "x", "y"]
    assert set(df.scene) == set(SCENES)


def test_time_step_is_0_4_s(df):
    dt = df.groupby(["scene", "person"])["t"].diff().dropna()
    assert np.isclose(dt.median(), ANNOT_DT)


def test_no_duplicate_samples(df):
    assert not df.duplicated(["scene", "person", "t"]).any()
