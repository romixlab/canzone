// The canzone logo: a mark (two beamed notes that are also a CAN bus) and the wordmark. Canzone is Italian for "song".
// The upper beam is CAN_H, the lower one CAN_L. They run close together, the recessive level, and part for one
// dominant bit. The stems are the stubs to the nodes, the heads.
// Every point is laid out on a level bus, then sheared, so beams, stems and heads keep one slope.
// render.typ picks a variant and a size; `just logo` exports them all.

#let themes = (
  light: (ink: rgb("#373c42"), accent: rgb("#0891b2")),
  dark: (ink: rgb("#dddddd"), accent: rgb("#22d3ee")),
)
// The icon's tile and the social card are dark, whatever the page around them.
#let tile-fill = rgb("#0f0f10")

// Strokes: the full mark, and a heavier one for the small icon, where thin lines would blur.
#let regular = (beam: 54pt, stem: 38pt, gap: 24pt, rise: 80pt)
#let heavy = (beam: 66pt, stem: 56pt, gap: 34pt, rise: 66pt)

#let slope = 0.16         // how much the beams climb, per width
#let bus = (137pt, 677pt) // the ends of the beams, flush with the outer sides of the stems
#let bit = (245pt, 569pt) // where the wires leave the recessive level and return to it
#let edge = 40pt          // the width of a bit's edge
#let recessive = 213pt    // the middle between the two wires, on the level bus
#let stem-len = 306pt     // from the middle of the lower beam to the middle of a head
#let head = (rx: 90pt, ry: 66pt, tilt: -22deg)

#let mark-size = (width: 677pt, height: 622pt)

#let shear(p) = (p.at(0), p.at(1) - slope * (p.at(0) - bus.at(0)))

// One wire as an outline: `y` is its centre line at the recessive level, `rise` how far the dominant bit moves it
// (negative: up).
#let wire(y, rise, thickness) = {
  let d = thickness / 2
  // An offset line meets its neighbour this far from the centre line's corner.
  let shift = d * calc.tan(calc.atan2(edge / 1pt, calc.abs(rise) / 1pt) / 2)
  let side(s) = {
    let k = if rise < 0pt { s * shift } else { -s * shift }
    let (a, b) = bit
    ((bus.at(0), y + s * d), (a + k, y + s * d), (a + edge + k, y + rise + s * d),
      (b - edge - k, y + rise + s * d), (b - k, y + s * d), (bus.at(1), y + s * d))
  }
  (side(-1) + side(1).rev()).map(shear)
}

// The head's outermost point to the right, from its middle: there the stem's outer side touches it.
#let touch = {
  let t = calc.atan2(head.rx / 1pt * calc.cos(head.tilt), -head.ry / 1pt * calc.sin(head.tilt))
  (head.rx * calc.cos(t) * calc.cos(head.tilt) - head.ry * calc.sin(t) * calc.sin(head.tilt),
    head.rx * calc.cos(t) * calc.sin(head.tilt) + head.ry * calc.sin(t) * calc.cos(head.tilt))
}

#let mark(theme: "light", weight: regular) = block(..mark-size, {
  let t = themes.at(theme)
  let apart = (weight.beam + weight.gap) / 2
  let low = recessive + apart
  place(top + left, polygon(..wire(recessive - apart, -weight.rise, weight.beam), fill: t.accent, stroke: none))
  place(top + left, polygon(..wire(low, weight.rise, weight.beam), fill: t.ink, stroke: none))
  for right in (bus.at(0) + weight.stem, bus.at(1)) {
    let left-side = right - weight.stem
    let (_, middle) = shear((right, low + stem-len))
    place(top + left, polygon(fill: t.ink, stroke: none, shear((left-side, low)), shear((right, low)),
      (right, middle + touch.at(1)), (left-side, middle + touch.at(1))))
    place(top + left, dx: right - touch.at(0) - head.rx, dy: middle - head.ry,
      rotate(head.tilt, ellipse(width: 2 * head.rx, height: 2 * head.ry, fill: t.ink, stroke: none)))
  }
})

// The wordmark: Audiowide, with the bus the crate is for in the accent.
#let wordmark-size = (width: 1000pt, height: 118pt)
#let wordmark(theme: "light") = block(..wordmark-size, context {
  let t = themes.at(theme)
  let word = text(font: "Audiowide", size: 200pt, top-edge: "bounds", bottom-edge: "bounds",
    text(fill: t.accent, "can") + text(fill: t.ink, "zone"))
  let size = measure(word)
  place(top + left, scale(x: wordmark-size.width / size.width * 100%, y: wordmark-size.height / size.height * 100%,
    origin: top + left, word))
})

// The mark above the wordmark.
#let lockup-gap = 64pt
#let lockup-size = (width: wordmark-size.width, height: mark-size.height + lockup-gap + wordmark-size.height)
#let lockup(theme: "light") = block(..lockup-size, {
  place(top + center, mark(theme: theme))
  place(bottom + left, wordmark(theme: theme))
})

// The app icon: the dark mark on a dark rounded tile, for avatars and rustdoc, on any background. The small one has
// heavier strokes and fills more of the tile, for favicons and sizes up to 48 px.
#let icon-size = 860pt
#let icon(small: false) = block(width: icon-size, height: icon-size, radius: 22%, fill: tile-fill, clip: true,
  align(center + horizon, if small { scale(108%, reflow: true, mark(theme: "dark", weight: heavy)) } else {
    mark(theme: "dark")
  }))
