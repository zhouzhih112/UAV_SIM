"""Opt-in mode names and validation for the R17 controller path."""

OFF = "OFF"
PAPER_GRAPH_ONLY = "PAPER_GRAPH_ONLY"
PAPER_OUTER_PX4_INNER = "PAPER_OUTER_PX4_INNER"
PAPER_FULL_RFTCC = "PAPER_FULL_RFTCC"
MODES = (
    OFF,
    PAPER_GRAPH_ONLY,
    PAPER_OUTER_PX4_INNER,
    PAPER_FULL_RFTCC,
)


def parse_paper_rftcc_mode(value):
    mode = str(value).strip().upper()
    if mode not in MODES:
        raise ValueError(
            "paper_rftcc_mode must be one of %s; got %r"
            % (", ".join(MODES), value)
        )
    return mode
