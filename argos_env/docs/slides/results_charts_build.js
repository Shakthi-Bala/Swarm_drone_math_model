// Results deck: one native bar chart per column of the results table.
// Values are exactly the user's table. Animation (Wipe, by category) is added afterwards by animate.py.
const pptxgen = require("pptxgenjs");
const { applyTheme } = require(process.env.SKILL + "/scripts/apply_theme.js") // SKILL = pptx skill dir;

const THEME = {
  name: "Swarm Night",
  headFontFace: "Calibri",
  bodyFontFace: "Calibri",
  colors: {
    dk1: "16181D", lt1: "FFFFFF", dk2: "1B2A41", lt2: "EEF1F5",
    accent1: "F2A541", accent2: "9AA3AE", accent3: "1B2A41", accent4: "3C8DBC",
    accent5: "6C7A89", accent6: "C9CED6", hlink: "3C8DBC", folHlink: "6C7A89",
  },
};
const HEX = { cbba: "F2A541", other: "AEB6C0", ref: "1B2A41", ink: "16181D", ink2: "4A5260", grid: "E3E6EA" };

// The user's table, verbatim. null = "-" in the table.
const ROWS = [
  ["Preassigned slots, straight lines (no avoidance)", 370, 0.00, 54.0, 1.80, 100],
  ["Phase 1 ORCA, preassigned slots", 1, 0.68, 58.2, 1.94, 92],
  ["Phase 2 greedy", 398, 0.00, 19.2, null, 18],
  ["Phase 2 greedy + claims", 205, 0.04, 36.1, 1.21, 96],
  ["Phase 3 probabilistic", 574, 0.00, 44.0, 1.47, 36],
  ["Phase 3 probabilistic + claims", 196, 0.05, 52.6, 1.76, 48],
  ["Phase 3 probabilistic + ORCA", 0, 0.81, 53.5, 1.79, 31],
  ["Phase 3 probabilistic + claims + ORCA", 0, 0.80, 55.6, 1.86, 42],
  ["Phase 4 auction (base)", 388, 0.02, 49.8, 1.67, 54],
  ["Phase 4 auction + eps-scale", 126, 0.02, 48.7, 1.63, 52],
  ["Phase 4 auction + switch", 1467, 0.01, 111.2, 3.72, 45],
  ["Phase 4 decide-then-fly + ORCA", 0, 0.80, 43.9, 1.47, 43],
  ["Phase 5 CBBA", 45, 0.19, 31.6, 1.06, 100],
  ["Optimal assignment (centralized, straight lines)", null, null, 29.9, 1.00, 100],
];

const pres = new pptxgen();
pres.layout = "LAYOUT_WIDE"; // 13.333 x 7.5 in
pres.theme = { headFontFace: THEME.headFontFace, bodyFontFace: THEME.bodyFontFace };
pres.title = "Results: decentralized drone show";
const C = pres.SchemeColor;

pres.defineSlideMaster({
  title: "CHART",
  background: { color: "FFFFFF" },
  objects: [
    { placeholder: { options: { name: "title", type: "title", x: 0.6, y: 0.35, w: 12.1, h: 0.75, fontSize: 26, bold: true,
      color: C.text2, valign: "top", margin: 0 }, text: "" } },
    { placeholder: { options: { name: "body", type: "body", x: 0.6, y: 1.1, w: 12.1, h: 0.45, fontSize: 16,
      color: C.accent5, valign: "top", margin: 0 }, text: "" } },
  ],
  slideNumber: { x: 12.4, y: 7.0, w: 0.5, h: 0.3, fontSize: 10, color: C.accent5 },
});
pres.defineSlideMaster({
  title: "DARK",
  background: { color: "1B2A41" },
  objects: [
    { placeholder: { options: { name: "title", type: "title", x: 0.8, y: 2.2, w: 11.7, h: 1.4, fontSize: 40, bold: true,
      color: C.background1, valign: "bottom", margin: 0 }, text: "" } },
    { placeholder: { options: { name: "body", type: "body", x: 0.8, y: 3.8, w: 11.7, h: 2.2, fontSize: 18,
      color: C.background2, valign: "top", margin: 0 }, text: "" } },
  ],
});

function legend(slide, withRef) {
  const items = [[HEX.cbba, "Phase 5 CBBA (our method)"], [HEX.other, "Other methods"]];
  if (withRef) items.push([HEX.ref, "Optimal (centralized reference)"]);
  let x = 0.6;
  for (const [col, txt] of items) {
    slide.addShape(pres.shapes.ROUNDED_RECTANGLE, { x, y: 1.68, w: 0.22, h: 0.22, rectRadius: 0.04,
      fill: { color: col }, line: { type: "none" }, objectName: "legend swatch" });
    slide.addText(txt, { x: x + 0.3, y: 1.6, w: 3.4, h: 0.38, fontSize: 14, color: C.text1, margin: 0,
      valign: "middle", isTextBox: true, objectName: "legend label" });
    x += 0.3 + txt.length * 0.105 + 0.45;
  }
}

const charts = []; // slide index -> number of categories, for animate.py
function chartSlide({ title, sub, col, fmt, notes, max }) {
  const rows = ROWS.filter((r) => r[col] !== null);
  const omitted = ROWS.filter((r) => r[col] === null).map((r) => r[0]);
  const slide = pres.addSlide({ masterName: "CHART" });
  slide.addText(title, { placeholder: "title" });
  slide.addText(sub, { placeholder: "body" });
  const hasRef = rows.some((r) => r[0].startsWith("Optimal"));
  legend(slide, hasRef);
  const colors = rows.map((r) => (r[0] === "Phase 5 CBBA" ? HEX.cbba : r[0].startsWith("Optimal") ? HEX.ref : HEX.other));
  const opts = {
    x: 0.45, y: 2.05, w: 12.45, h: omitted.length ? 4.85 : 5.05,
    barDir: "bar", barGapWidthPct: 45,
    chartColors: colors,
    catAxisOrientation: "maxMin", // first table row on top
    catAxisLabelColor: HEX.ink, catAxisLabelFontSize: 12, catAxisLabelFontFace: "+mn-lt",
    catAxisLineShow: false,
    valAxisHidden: true, valGridLine: { style: "none" }, catGridLine: { style: "none" },
    valAxisMinVal: 0,
    showValue: true, dataLabelPosition: "outEnd", dataLabelFormatCode: fmt,
    dataLabelColor: HEX.ink, dataLabelFontSize: 12, dataLabelFontFace: "+mn-lt",
    showLegend: false, showTitle: false,
  };
  if (max) opts.valAxisMaxVal = max;
  slide.addChart(pres.charts.BAR, [{ name: title, labels: rows.map((r) => r[0]), values: rows.map((r) => r[col]) }], opts);
  if (omitted.length) {
    slide.addText(`Not shown (no value in the table): ${omitted.join("; ")}`, { x: 0.6, y: 6.95, w: 11.5, h: 0.3,
      fontSize: 11, color: C.accent5, margin: 0, isTextBox: true, objectName: "omitted note" });
  }
  slide.addNotes(notes);
  charts.push({ slide: pres.slides.length, n: rows.length });
}

// 1 intro
let s = pres.addSlide({ masterName: "DARK" });
s.addText("Results: 50 drones, 8 formations", { placeholder: "title" });
s.addText([
  { text: "Every method flies the same show. Each of the next slides compares them on one measure.", options: { breakLine: true } },
  { text: "Bars build in one at a time, in table order; ", options: {} },
  { text: "Phase 5 CBBA", options: { color: HEX.cbba, bold: true } },
  { text: " is the highlighted bar.", options: {} },
], { placeholder: "body" });
s.addNotes("Every method flies the same 50-drone show with 8 formations, 25 s each. The next five slides each compare the methods on one measure from the results table. The orange bar is our final method, Phase 5 CBBA; the dark bar, where shown, is the centralized optimal assignment, which is the best any method could do on distance.");

chartSlide({ title: "Collisions: ORCA removes them; CBBA has the fewest without it",
  sub: "Times two drones came closer than 0.7 m during the show  ·  fewer is better", col: 1, fmt: "#,##0",
  notes: "A collision here means two drone centres closer than 0.7 m, so their bodies touch. Every method that runs ORCA collision avoidance has 0 or 1. Among methods without avoidance, CBBA has the fewest: 45. Auction + switch is the outlier at 1,467 because drones keep switching slots and crossing paths." });
chartSlide({ title: "Closest approach: CBBA stays apart best without avoidance",
  sub: "Smallest gap between any two drones  ·  larger is safer; bodies touch below 0.7 m",
  col: 2, fmt: '0.00" m"', max: 1.0,
  notes: "This is the single closest pass in the whole show. ORCA methods never get closer than 0.68 to 0.81 m. Without avoidance, most methods reach 0 to 0.05 m, which is a direct hit; CBBA's closest pass is 0.19 m." });
chartSlide({ title: "Distance: CBBA flies 31.6 m per drone, near the 29.9 m optimum",
  sub: "Average distance each drone flies over the whole show  ·  shorter is better", col: 3, fmt: '0.0" m"',
  notes: "Average distance flown per drone. The centralized optimum is 29.9 m; CBBA flies 31.6 m. Greedy looks shortest at 19.2 m, but only because it fills 18% of the slots: most drones never reach a formation. Auction + switch flies 111.2 m because drones keep changing their target." });
chartSlide({ title: "Distance vs. optimum: CBBA is only 6% above it",
  sub: "Distance per drone ÷ optimal distance  ·  1.00 = optimal, lower is better", col: 4, fmt: '0.00"×"',
  notes: "The same distance, divided by the optimal 29.9 m, so 1.00 is the best possible. CBBA is 1.06, only 6% above the optimum, while the next best is greedy + claims at 1.21. Greedy has no value because it completes too few formations for the distance to mean anything." });
chartSlide({ title: "Completion: CBBA fills every formation (100%)",
  sub: "Share of formation slots filled by a drone  ·  higher is better", col: 5, fmt: '0"%"', max: 110,
  notes: "How much of each formation actually gets filled. CBBA reaches 100%, the same as the optimum. Preassigned slots also reach 100%, but with 370 collisions and 1.8 times the optimal distance. Every other method leaves part of the show empty." });

// table slide: the user's table as given
const tSlide = pres.addSlide({ masterName: "CHART" });
tSlide.addText("All results", { placeholder: "title" });
tSlide.addText("50 drones, 8 formations, one run each", { placeholder: "body" });
const head = ["Method", "Collisions", "Closest approach", "Distance per drone", "÷ optimal", "Formation completion"]
  .map((t, i) => ({ text: t, options: { bold: true, color: "FFFFFF", fill: { color: HEX.ref }, align: i ? "center" : "left" } }));
const body = ROWS.map((r) => {
  const cb = r[0] === "Phase 5 CBBA";
  const cell = (t, i) => ({ text: t, options: { align: i ? "center" : "left", bold: cb, fill: { color: cb ? "FCEBCF" : "FFFFFF" } } });
  return [r[0], r[1] === null ? "-" : String(r[1]), r[2] === null ? "-" : r[2].toFixed(2) + " m", r[3].toFixed(1) + " m",
          r[4] === null ? "-" : r[4].toFixed(2), r[5] + "%"].map(cell);
});
tSlide.addTable([head, ...body], { x: 0.6, y: 1.75, w: 12.1, colW: [4.9, 1.3, 1.5, 1.6, 1.2, 1.6], fontSize: 12.5,
  color: HEX.ink, border: { type: "solid", pt: 0.75, color: "D5D9DF" }, rowH: 0.33, margin: [0, 6, 0, 6], valign: "middle" });
tSlide.addNotes("The full table the charts were built from.");

(async () => {
  const out = process.argv[2];
  await pres.writeFile({ fileName: out });
  await applyTheme(out, THEME);
  require("fs").writeFileSync(out + ".charts.json", JSON.stringify(charts));
  console.log("wrote", out, JSON.stringify(charts));
})();
