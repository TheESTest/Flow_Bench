"""Tests, runs, repeatability, baseline comparison and saving — no hardware, no screen."""

import json
import math

import pytest

from flowbench.session import (FlowTest, Point, TestInfo, list_tests, pressure_key, significant,
                               stats, t95)


def pt(target, cfm, direction="Intake", k=1.0):
    key, label = pressure_key(target)
    return Point(key=key, label=label, x=float(target), direction=direction, acfm=cfm, cfm_ref=cfm,
                 density_k=k, test_inh2o=float(target), target_inh2o=float(target))


def run_with(test, name, flows, mode="pressure"):
    r = test.new_run(name, mode)
    for target, cfm in flows:
        r.upsert(pt(target, cfm))
    return r


# ---------------------------------------------------------------- statistics
def test_stats_of_three_repeats():
    s = stats([100.0, 101.0, 102.0])
    assert (s.n, s.mean, s.lo, s.hi) == (3, 101.0, 100.0, 102.0)
    assert s.sd == pytest.approx(1.0)                 # sample (n-1) standard deviation
    assert s.cv_pct == pytest.approx(100 / 101)


def test_single_run_has_no_spread():
    s = stats([100.0, float("nan"), None])
    assert s.n == 1 and math.isnan(s.sd) and math.isnan(s.cv_pct)


def test_t95_matches_the_table_and_interpolates():
    assert t95(2) == pytest.approx(4.303) and t95(10) == pytest.approx(2.228)
    assert 3.182 < t95(2.99) < 3.19          # nearly df 3, not rounded down to df 2
    assert t95(0.5) == pytest.approx(12.706) and t95(1e12) == pytest.approx(1.960)


def test_a_clear_gain_is_real_and_a_small_one_is_noise():
    base = stats([100.0, 100.5, 99.5])
    assert significant(base, stats([105.0, 105.4, 104.6])) is True       # +5 %, scatter 0.5 %
    assert significant(base, stats([100.3, 101.0, 99.9])) is False      # +0.4 %, inside the scatter
    assert significant(base, stats([105.0])) is None                    # one run can't show its scatter


# ---------------------------------------------------------------- runs
def test_repeats_are_numbered_and_coloured_by_name(tmp_path):
    t = FlowTest(tmp_path)
    a1 = run_with(t, "Stock", [(10, 50)])
    b1 = run_with(t, "Port 1", [(10, 53)])
    a2 = run_with(t, "Stock", [(10, 51)])
    assert t.run_title(a1) == "Stock #1" and t.run_title(a2) == "Stock #2"
    assert t.run_title(b1) == "Port 1"
    assert t.color_slot("Stock") == 0 and t.color_slot("Port 1") == 1
    a1.shown = False                                   # hiding never repaints the others
    assert t.color_slot("Port 1") == 1
    assert list(t.groups("pressure")) == ["Stock", "Port 1"]
    assert len(t.groups("pressure")["Stock"]) == 1     # hidden runs drop out of the stats


def test_rerecording_a_point_replaces_it(tmp_path):
    t = FlowTest(tmp_path)
    r = run_with(t, "Stock", [(10, 50)])
    assert r.upsert(pt(10, 52)) is True
    assert len(r.points) == 1 and r.points[0].acfm == 52


def test_an_abandoned_empty_run_is_dropped(tmp_path):
    t = FlowTest(tmp_path)
    t.new_run("Typo", "lift")
    t.new_run("Stock", "lift")
    assert [r.name for r in t.runs] == ["Stock"]


def test_compare_against_the_baseline(tmp_path):
    t = FlowTest(tmp_path)
    for flows in ([(10, 50.0), (28, 84.0)], [(10, 50.2), (28, 84.3)], [(10, 49.8), (28, 83.7)]):
        run_with(t, "Stock", flows)
    for flows in ([(10, 53.0), (28, 88.9)], [(10, 53.2), (28, 89.1)], [(10, 52.8), (28, 88.7)]):
        run_with(t, "Port 1", flows)
    base, n_base, groups = t.compare("pressure", std_air=False)
    assert base == "Stock" and n_base == 3
    (g,) = groups
    assert g["name"] == "Port 1" and g["runs"] == 3
    r10 = next(r for r in g["rows"] if r["key"] == "10")
    assert r10["delta"] == pytest.approx(3.0) and r10["pct"] == pytest.approx(6.0)
    assert all(r["real"] for r in g["rows"])

    t.baseline = "Port 1"                              # pick a different baseline
    base, _n, groups = t.compare("pressure", std_air=False)
    assert base == "Port 1" and groups[0]["mean_pct"] < 0


def test_std_air_scales_every_number(tmp_path):
    t = FlowTest(tmp_path)
    r = t.new_run("Stock", "pressure")
    r.upsert(pt(10, 50.0, k=1.02))
    (v,) = t.group_points(t.groups("pressure")["Stock"], "pressure", std_air=True).values()
    assert v["stats"].mean == pytest.approx(51.0)


# ---------------------------------------------------------------- disk
def test_save_and_reopen(tmp_path):
    t = FlowTest(tmp_path, TestInfo("Pro Xe", "Turbo manifold", "PX-1001", "T4 flange"))
    run_with(t, "Stock", [(10, 50.0), (28, 84.0)])
    r2 = run_with(t, "Port 1", [(10, 53.0)])
    r2.points[0].other_acfm = float("nan")             # must survive as null, not invalid JSON
    t.baseline = "Stock"
    folder = t.save()

    assert folder.name.endswith("Pro Xe - Turbo manifold")
    json.loads((folder / "test.json").read_text(encoding="utf-8"))   # strict JSON parses
    csvs = sorted(p.name for p in folder.glob("*.csv"))
    assert csvs == ["run01 Stock.csv", "run02 Port 1.csv"]
    header, row1 = (folder / "run01 Stock.csv").read_text(encoding="utf-8").splitlines()[:2]
    assert header.startswith("timestamp,customer,part_name,part_number,run,repeat,mode,point")
    assert "Pro Xe" in row1 and "T4 flange" in row1

    back = FlowTest.load(folder)
    assert back.info.part_number == "PX-1001" and back.baseline == "Stock"
    assert [(r.name, len(r.points)) for r in back.runs] == [("Stock", 2), ("Port 1", 1)]
    assert back.runs[1].points[0].other_acfm is None
    assert list_tests(tmp_path)[0][2].customer == "Pro Xe"


def test_rename_and_delete_tidy_the_csvs(tmp_path):
    t = FlowTest(tmp_path)
    a = run_with(t, "Run 1", [(10, 50.0)])
    b = run_with(t, "Run 2", [(10, 51.0)])
    folder = t.save()
    t.rename_run(a, "Stock")
    t.delete_run(b)
    t.save()
    assert sorted(p.name for p in folder.glob("*.csv")) == ["run01 Stock.csv"]


def test_folder_follows_the_customer_name(tmp_path):
    t = FlowTest(tmp_path)
    run_with(t, "Stock", [(10, 50.0)])
    first = t.save()
    assert first.name.endswith("Untitled test")
    t.info.customer = "Pro Xe"
    second = t.save()
    assert second.name.endswith("Pro Xe") and not first.exists()


def test_saving_one_run_leaves_the_others_alone(tmp_path):
    t = FlowTest(tmp_path)
    a = run_with(t, "Stock", [(10, 50.0)])
    b = run_with(t, "Port 1", [(10, 53.0)])
    folder = t.save()
    before = (folder / "run01 Stock.csv").stat().st_mtime_ns
    b.upsert(pt(20, 70.0))
    t.save(only=b)
    assert (folder / "run01 Stock.csv").stat().st_mtime_ns == before
    assert "20" in (folder / "run02 Port 1.csv").read_text(encoding="utf-8")
    assert len(FlowTest.load(folder).runs[1].points) == 2          # test.json has it too
