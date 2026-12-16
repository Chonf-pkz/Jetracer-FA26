import json

from tools import check_decisions


def report(records):
    return dict(scans=2, decisions=len(records), matched=len(records), unmatched=0,
                without_scan=0, scans_with_decision=len(records), delay_median_s=0.1,
                delay_max_s=0.1, largest_gap_s=0.1, states={"forward": len(records)},
                records=records)


def write_log(path, records):
    path.write_text("".join(json.dumps(record) + "\n" for record in records), encoding="utf-8")


def test_explicit_wrong_log_returns_failure(tmp_path, monkeypatch, capsys):
    bag = tmp_path / "run.bag"
    bag.touch()
    log = tmp_path / "decision_wrong.jsonl"
    write_log(log, [{"seq": 0, "wall_s": 500}])
    monkeypatch.setattr(check_decisions, "analyse", lambda *args: report([{"seq": 0, "wall_s": 100}]))

    assert check_decisions.main([str(bag), "--log", str(log)]) == 1
    assert "0/1" in capsys.readouterr().out


def test_log_dir_uses_record_content_and_allows_extra_rows(tmp_path, monkeypatch, capsys):
    bag = tmp_path / "run.bag"
    bag.touch()
    record = {"seq": 1, "wall_s": 100}
    write_log(tmp_path / "decision_01.jsonl", [{"seq": 0, "wall_s": 99}, record])
    write_log(tmp_path / "decision_99.jsonl", [{"seq": 1, "wall_s": 500}])
    monkeypatch.setattr(check_decisions, "analyse", lambda *args: report([record]))

    assert check_decisions.main([str(bag), "--log-dir", str(tmp_path)]) == 0
    assert "decision_01.jsonl" in capsys.readouterr().out


def test_log_dir_reports_no_match_or_ambiguous_match(tmp_path, monkeypatch, capsys):
    bag = tmp_path / "run.bag"
    bag.touch()
    record = {"seq": 1, "wall_s": 100}
    monkeypatch.setattr(check_decisions, "analyse", lambda *args: report([record]))
    args = [str(bag), "--log-dir", str(tmp_path)]

    assert check_decisions.main(args) == 1
    assert "no matching" in capsys.readouterr().err
    for name in ("decision_01.jsonl", "decision_02.jsonl"):
        write_log(tmp_path / name, [record])
    assert check_decisions.main(args) == 1
    assert "multiple matching" in capsys.readouterr().err
