#pragma once

#include <cmath>

#include <QPainter>
#include <QRadialGradient>
#include <QRectF>

// The two beads of the experiment mode atom, ported from the kit's runtime/little-boss.js.
// The orbits never move so they are images, only the beads are computed. canvas is where the
// 362x390 character canvas is on screen. Call it with front=false before the character and
// front=true after it.
inline void drawAtomBeads(QPainter &p, const QRectF &canvas, double seconds, bool front) {
  const double scale = canvas.width() / 362.;
  for (int ring = 0; ring < 2; ++ring) {
    const double a = seconds * 1.25 + ring * M_PI;
    const double rot = ring ? -0.52 : 0.52;
    const double sn = std::sin(a), x = 116. * std::cos(a), y = 70. * sn;
    if (front && sn <= 0.) continue;

    const double depth = (sn + 1.) / 2.;
    const QPointF center(canvas.x() + (181. + x * std::cos(rot) - y * std::sin(rot)) * scale,
                         canvas.y() + (128. + x * std::sin(rot) + y * std::cos(rot)) * scale);
    const double r = (3.3 + 4.4 * depth) * scale;
    QRadialGradient g(center, r, center - QPointF(r * 0.3, r * 0.4));
    g.setColorAt(0.0, QColor(0xff, 0xb4, 0x49));
    g.setColorAt(0.35, QColor(0xff, 0x73, 0x14));
    g.setColorAt(0.7, QColor(0xed, 0x4b, 0x00));
    g.setColorAt(1.0, QColor(0xb9, 0x2e, 0x00));
    p.save();
    p.setOpacity(0.4 + 0.6 * depth);
    p.setPen(Qt::NoPen);
    p.setBrush(g);
    p.drawEllipse(center, r, r);
    p.restore();
  }
}
