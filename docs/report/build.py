"""Builds the SynapSense one-page report (.docx); Word then exports it to PDF.

Layout follows the user's EE4144 reports: Times New Roman, centred bold title and author
line, two-column body, page number at the bottom centre.
"""

import sys
from pathlib import Path

from docx import Document
from docx.enum.section import WD_SECTION
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Inches, Pt, RGBColor

OUT = Path(sys.argv[1])
PHOTO = Path(__file__).with_name("device.jpg")
BODY_PT = 9.5
FONT = "Times New Roman"

doc = Document()
sec = doc.sections[0]
sec.page_width, sec.page_height = Inches(8.5), Inches(11)
for side in ("left_margin", "right_margin"):
    setattr(sec, side, Inches(0.55))
sec.top_margin, sec.bottom_margin = Inches(0.45), Inches(0.45)
sec.footer_distance = Inches(0.25)

normal = doc.styles["Normal"]
normal.font.name = FONT
normal.font.size = Pt(BODY_PT)
normal.element.rPr.rFonts.set(qn("w:eastAsia"), FONT)
pf = normal.paragraph_format
pf.space_before, pf.space_after, pf.line_spacing = Pt(0), Pt(2.5), 1.0


def para(text="", bold=False, size=None, align=None, after=None, before=None, italic=False):
    p = doc.add_paragraph()
    if text:
        add_runs(p, text, bold=bold, size=size, italic=italic)
    if align is not None:
        p.alignment = align
    if after is not None:
        p.paragraph_format.space_after = Pt(after)
    if before is not None:
        p.paragraph_format.space_before = Pt(before)
    return p


def add_runs(p, text, bold=False, size=None, italic=False):
    """**bold** spans inside text."""
    for i, chunk in enumerate(text.split("**")):
        if not chunk:
            continue
        r = p.add_run(chunk)
        r.bold = bold or (i % 2 == 1)
        r.italic = italic
        if size:
            r.font.size = Pt(size)
    return p


def heading(text):
    p = para(text, bold=True, size=11, before=3, after=1.5)
    p.paragraph_format.keep_with_next = True
    return p


def bullet(text):
    p = para(after=1)
    p.paragraph_format.left_indent = Inches(0.13)
    p.paragraph_format.first_line_indent = Inches(-0.1)
    add_runs(p, "• " + text)
    return p


def table(rows, widths, header=True, size=8):
    t = doc.add_table(rows=len(rows), cols=len(rows[0]))
    t.style = "Table Grid"
    t.alignment = WD_TABLE_ALIGNMENT.CENTER
    for r, row in enumerate(rows):
        for c, text in enumerate(row):
            cell = t.cell(r, c)
            cell.width = Inches(widths[c])
            cell.paragraphs[0].paragraph_format.space_after = Pt(0)
            add_runs(cell.paragraphs[0], text, bold=header and r == 0, size=size)
            if header and r == 0:
                shd = OxmlElement("w:shd")
                shd.set(qn("w:val"), "clear")
                shd.set(qn("w:fill"), "E7E6E6")
                cell._tc.get_or_add_tcPr().append(shd)
    # Tight cell margins.
    tblPr = t._tbl.tblPr
    mar = OxmlElement("w:tblCellMar")
    for side, v in (("top", 10), ("bottom", 10), ("left", 50), ("right", 50)):
        e = OxmlElement(f"w:{side}")
        e.set(qn("w:w"), str(v))
        e.set(qn("w:type"), "dxa")
        mar.append(e)
    tblPr.append(mar)
    para(after=1).paragraph_format.line_spacing = Pt(3)
    return t


# ---- title (single column) -----------------------------------------------------------
para("SynapSense: Wrist-Worn Generalized Tonic-Clonic Seizure Detector", bold=True, size=15,
     align=WD_ALIGN_PARAGRAPH.CENTER, after=0)
para("Glen Yang (gfy205), Lucas Caceres (lc4630), Aditya Ambani (asa8202)",
     size=9, align=WD_ALIGN_PARAGRAPH.CENTER, after=0)
para("EE4144 Intro to Embedded Systems, Fall 2026 | Embedded Challenge | "
     "Educational prototype, not a medical device", size=8.5, align=WD_ALIGN_PARAGRAPH.CENTER, after=4)

# ---- two-column body ------------------------------------------------------------------
body = doc.add_section(WD_SECTION.CONTINUOUS)
cols = body._sectPr.xpath("./w:cols")
cols = cols[0] if cols else OxmlElement("w:cols")
cols.set(qn("w:num"), "2")
cols.set(qn("w:space"), "300")
if cols.getparent() is None:
    body._sectPr.append(cols)

heading("1. What It Detects")
para("SynapSense watches for the **clonic phase of a generalized tonic-clonic (GTC) seizure**: "
     "sustained, rhythmic, vigorous jerking of the arm. A **pre-alert** follows 3 s of "
     "seizure-like motion and the event is **confirmed after 10 s**, which on the wrist was 9-12 s "
     "after the jerking began (requirement: within 20 s). Brief shakes, impacts and everyday motion "
     "(typing, walking, jogging) do not alarm, and one seizure produces one alert however long it "
     "lasts.")

heading("2. How It Works")
para("**Hardware.** A Seeed XIAO nRF52840 Sense and a LiPo cell sit in a 3D-printed case on a "
     "22 mm strap (Figure 1). The on-board LSM6DS3TR-C IMU (±16 g, ±2000 °/s) raises an "
     "interrupt for every sample at 54 Hz and the CPU sleeps in between. At power-up the board "
     "measures the gyroscope offset and its true sample rate while held still for 2.5 s.")
para("**Signal processing.** Every second the firmware analyses the last 4.7 s (256 samples). The "
     "x, y and z axes are always combined as a vector, so the result does not depend on how the "
     "wrist is turned. A second counts as **hot** only if all three hold:")
bullet("**strength**: RMS acceleration with gravity removed ≥ 0.6 g;")
bullet("**rotation**: RMS angular rate ≥ 250 °/s;")
bullet("**rhythm**: the 3-axis autocorrelation peaks ≥ 0.4 at a period of 2.5-8 Hz.")
para("The dominant frequency (FFT, arduinoFFT), energy, peak-to-peak and jerk are also computed and "
     "plotted in Teleplot. The thresholds were tuned on recordings from the wrist: jogging "
     "(2.3 Hz) and tooth-brushing (about 180 °/s) fall below them, simulated seizures "
     "(5-7 Hz, 330-1300 °/s) above.")
para("**Decision.** 3 hot seconds in a row raise the pre-alert; 10 hot seconds in the episode confirm "
     "the event, and the 10 s of raw data before it are saved for download over USB. 5 still "
     "seconds (below 0.25 g) clear the alarm; jerking within the next 30 s counts as the same seizure.")

pic = doc.add_paragraph()
pic.alignment = WD_ALIGN_PARAGRAPH.CENTER
pic.paragraph_format.space_after = Pt(0)
pic.add_run().add_picture(str(PHOTO), width=Inches(2.6))
cap = para("Figure 1. The 3D-printed case on a 22 mm strap, with the XIAO nRF52840 Sense and LiPo "
           "inside. The blue status LED shows through the LED window; the hole below it reaches the "
           "reset button.",
           size=7.5, italic=True, after=3)

heading("3. Alerts")
table([
    ["LED", "Meaning"],
    ["Short blink every 5 s: **blue** / **green**", "Monitoring; no phone / phone connected"],
    ["**Red blinking** (2 Hz)", "Pre-alert: possible seizure, cancel if fine"],
    ["**Solid red**", "Seizure confirmed (until ACK, or 60 s after it ends)"],
    ["Red and blue alternating", "Sensor fault; the board recovers by itself"],
    ["Red, green, blue at power-up", "Self-test"],
], [1.55, 1.9])
para("**Phone (Bluetooth LE).** In nRF Connect, connect to **Glen**, open service "
     "D96E0001-3B84-4843-8030-0CFB9656EB19, set values to UTF-8 and subscribe:"
     ).paragraph_format.keep_with_next = True  # keep the instruction with its list
bullet("**Alert** (…0002): TYPE,id,confidence,time. PRE = pre-alert, EVT = seizure confirmed, "
       "CLR = over, CAN = cancelled, TST = test, FLT = sensor fault.")
bullet("**Status** (…0003), every 10 s: ST,state,battery %,uptime. State 0 monitoring, 1 pre-alert, "
       "2 alarm, 3 cooldown, 4 fault.")
bullet("**Control** (…0004): write **TEST** (test alert), **ACK** (silence the alarm) or **CANCEL** "
       "(dismiss a false pre-alert). The standard Battery service is also offered.")

heading("4. Using It")
para("Wear the case snug on either wrist; orientation does not matter. Keep the arm still for 3 s "
     "after power-up while the board calibrates. Charge through USB-C (remove the plug). The battery "
     "level appears about 30 s after power-up and shows “-” without a cell. The small hole "
     "beside the USB-C port reaches the reset button: press once to restart, twice quickly to load "
     "new firmware. If a pre-alert is wrong (for example vigorous tooth-brushing), send CANCEL "
     "within about 7 s.")

heading("5. Testing (worn, final firmware)")
table([
    ["Scenario", "Result"],
    ["Seizure, 30 s of jerking", "Event 9.2-11.5 s after onset (4 runs)"],
    ["Tonic-clonic, fast jerking", "Event 3.3-12 s after the jerking begins"],
    ["Rest, desk work, walking, jogging, table slaps", "No event"],
    ["5 s shake", "No event (the pre-alert cancels itself)"],
    ["CANCEL during a pre-alert", "No event through 30 s more jerking"],
    ["Bluetooth", "Alert latency 32-46 ms; re-advertises in 0.2 s"],
    ["IMU power cut (test command)", "Fault in 1.1 s, recovered in 3.2 s"],
], [1.75, 1.7])
para("Automated checkers verify the serial, data-dump and Bluetooth behaviour, and 44 host tests "
     "include replays of the recorded wrist motion.")

heading("6. Limitations")
para("Not a medical device. Only the clonic jerking is detected; the tonic (stiffening) phase looks "
     "like stillness. Jerking slower than 2.5 Hz or gentler than 250 °/s is missed, because it "
     "looks like jogging. Very vigorous tooth-brushing can trigger a pre-alert and event (cancel it). "
     "The thresholds were tuned on one person simulating seizures, and the Bluetooth link is open "
     "(no pairing).")

# ---- footer page number ---------------------------------------------------------------
for s in doc.sections:
    s.footer.is_linked_to_previous = True
fp = doc.sections[0].footer.paragraphs[0]
fp.alignment = WD_ALIGN_PARAGRAPH.CENTER
run = fp.add_run()
for tag, text in (("begin", None), (None, "PAGE"), ("end", None)):
    if tag:
        e = OxmlElement("w:fldChar")
        e.set(qn("w:fldCharType"), tag)
    else:
        e = OxmlElement("w:instrText")
        e.set(qn("xml:space"), "preserve")
        e.text = text
    run._r.append(e)
run.font.size = Pt(9)

doc.save(OUT)
print("wrote", OUT)
