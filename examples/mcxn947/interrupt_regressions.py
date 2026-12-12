"""Build race tests with interrupt injection in a disposable HAL copy.

Run from the example directory, then use probe-rs run on the printed ELF.
The normal HAL and firmware builds contain no test hooks.
"""
from pathlib import Path
import shutil
import subprocess
import tempfile

example = Path(__file__).resolve().parent
root = example.parents[1]
target = example / "target" / "interrupt-tests"


def inject(path, anchor, code):
    source = path.read_text()
    assert source.count(anchor) == 1, anchor
    path.write_text(source.replace(anchor, anchor + "\n" + code))


with tempfile.TemporaryDirectory(dir=root) as tmp:
    work = Path(tmp)
    hal = work / "embassy-mcxa"
    board = work / "examples/mcxn947"
    for src, dst in [(root / "embassy-mcxa", hal), (example, board)]:
        shutil.copytree(src, dst, ignore=shutil.ignore_patterns("target"))
        manifest = dst / "Cargo.toml"
        manifest.write_text(manifest.read_text().replace(
            'path = "../' if dst == hal else 'path = "../../',
            f'path = "{root}/'
        ).replace(str(root / "embassy-mcxa"), str(hal)))

    (board.parent / "mcxa266").symlink_to(example.parent / "mcxa266")
    # Queue an actual RX edge while masked so its ISR runs at the first
    # instruction boundary after the driver unmasks interrupts.
    inject(hal / "src/lpuart/edge_wake.rs", "regs.baud().modify(|w| w.set_rxedgie(true));", """
            if !regs.ctrl().read().loops() {
                regs.ctrl().modify(|w| w.set_loops(true));
                regs.data().write(|w| w.0 = 0x55);
                cortex_m::asm::delay(30000);
            }""")
    # Sample the clock gate from an interrupt at each ownership transition.
    pend = "if index == 2 { cortex_m::peripheral::SCB::set_pendsv(); }"
    inject(hal / "src/clocks/mcxn.rs", "let claim = claim_flexcomm(index, function)?;", pend)
    inject(hal / "src/lpuart/mod.rs", "release_flexcomm(info.flexcomm_index, FlexcommFunction::Uart) {",
           pend.replace("index", "info.flexcomm_index"))
    shutil.copyfile(example / "interrupt_regressions.rs", board / "src/bin/interrupt_regressions.rs")
    subprocess.run(["cargo", "build", "--release", "--bin", "interrupt_regressions",
                    "--target-dir", target], cwd=board, check=True)
    print(target / "thumbv8m.main-none-eabihf/release/interrupt_regressions")
