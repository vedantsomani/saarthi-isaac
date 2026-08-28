from saarthi.inspection import inspect_targets
def test_inspection_findings():
    rows = inspect_targets(("tank", "roof"), detections=("tank",), geotag_error_m=.4)
    assert rows[0].detected and not rows[1].detected and rows[0].geotag_error_m == .4
