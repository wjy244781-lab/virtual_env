#include "gui.hpp"
#include <QApplication>
#include <QImage>
#include <QPainter>
#include <QPainterPath>
#include <algorithm>
#include <numeric>

namespace ve {
void drawMap(QPainter& g, const QRect& area, const Scene& scene, const Config& cfg, const Frame& f,
             Layers layers) {
    g.save();
    g.setRenderHint(QPainter::Antialiasing);
    g.fillRect(area, QColor("#101b29"));
    Vec lo = scene.lower().cwiseMin(f.body.p - Vec(1, 1, 0)),
        hi = scene.upper().cwiseMax(f.body.p + Vec(1, 1, 0));
    double k = std::min(area.width() * .94 / (hi.x() - lo.x()), area.height() * .88 / (hi.y() - lo.y()));
    auto xy = [&](const auto& v) {
        return QPointF(area.center().x() + (v.x() - (lo.x() + hi.x()) * .5) * k,
                       area.center().y() - (v.y() - (lo.y() + hi.y()) * .5) * k);
    };
    auto drawSurface = [&](const Surface& obj, const QColor& fill) {
        g.setPen(QPen(fill, 1));
        g.setBrush(fill);
        for (auto [a, b, c] : obj.faces) {
            QPointF pts[] = {xy(obj.vertices[a]), xy(obj.vertices[b]), xy(obj.vertices[c])};
            g.drawPolygon(pts, 3);
        }
    };
    QColor gridColor("#213246");
    if (layers.environment) {
        const auto& surfaces = scene.surfaces();
        auto floor = std::find_if(surfaces.begin(), surfaces.end(), isWhiteFloor);
        if (floor != surfaces.end()) {
            drawSurface(*floor, Qt::white);
            gridColor.setAlpha(32);
        }
    }
    if (layers.grid) {
        double d = std::max(1., std::ceil(12 / k));
        g.setPen(QPen(gridColor, 1));
        for (double x = std::ceil(lo.x() / d) * d; x <= hi.x(); x += d)
            g.drawLine(xy(Vec(x, lo.y(), 0)), xy(Vec(x, hi.y(), 0)));
        for (double y = std::ceil(lo.y() / d) * d; y <= hi.y(); y += d)
            g.drawLine(xy(Vec(lo.x(), y, 0)), xy(Vec(hi.x(), y, 0)));
    }
    if (layers.environment)
        for (const auto& obj : scene.surfaces()) {
            if (obj.name == "floor" || obj.name == "ceiling")
                continue;
            const auto& c = obj.color;
            drawSurface(obj, QColor::fromRgbF(.6 * c.x(), .6 * c.y(), .6 * c.z()));
        }
    if (f.cloud) {
        const auto& scan = *f.cloud;
        if (layers.rays) {
            g.setPen(QPen(QColor(66, 225, 213, 90), 1));
            int ring = std::min_element(cfg.elevation_deg.begin(), cfg.elevation_deg.end(),
                                        [](double a, double b) { return std::abs(a) < std::abs(b); }) -
                       cfg.elevation_deg.begin();
            for (const auto& pt : scan.points)
                if (pt.ring == ring && pt.column % std::max(1, cfg.columns / 60) == 0)
                    g.drawLine(xy(scan.columns[pt.column].p), xy(pt.world));
        }
        if (layers.points) {
            g.setPen(QPen(QColor("#47e2cd"), 2.25, Qt::SolidLine, Qt::RoundCap));
            QPolygonF dots;
            int stride = std::max(1, int(cfg.elevation_deg.size() / 8));
            for (auto& pt : scan.points)
                if (pt.ring % stride == 0 && pt.world.z() > .04)
                    dots << xy(pt.world);
            g.drawPoints(dots);
        }
    }
    if (layers.trail && f.trail.size() > 1) {
        QPolygonF track;
        for (const auto& p : f.trail)
            track << xy(p);
        g.setPen(QPen(QColor("#ffb345"), 3, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        g.setBrush(Qt::NoBrush);
        g.drawPolyline(track);
        g.drawEllipse(track.first(), 4, 4);
    }
    auto body = [&](double x, double y) { return xy(f.body.point({x, y, 0})); };
    for (double x : {-.43, .43})
        for (double y : {-.48, .48}) {
            QPolygonF tire;
            tire << body(x - .22, y - .115) << body(x + .22, y - .115) << body(x + .22, y + .115)
                 << body(x - .22, y + .115);
            g.setPen(QPen(QColor("#617488"), 1));
            g.setBrush(QColor("#0b1119"));
            g.drawPolygon(tire);
        }
    QPolygonF car;
    car << body(-.65, -.42) << body(.64, -.42) << body(.64, .42) << body(-.65, .42);
    g.setBrush(QColor("#2383e7"));
    g.setPen(QPen(QColor("#c3dcff"), 1.5));
    g.drawPolygon(car);
    QPolygonF arrow;
    arrow << body(.23, .06) << body(.87, .06) << body(.87, .2) << body(1.24, 0) << body(.87, -.2)
          << body(.87, -.06) << body(.23, -.06);
    g.setBrush(Qt::white);
    g.setPen(Qt::NoPen);
    g.drawPolygon(arrow);
    auto origin = xy((f.body * cfg.lidar_mount).p);
    g.setPen(QPen(QColor("#0b2741"), 3));
    g.drawEllipse(origin, k * .18, k * .18);
    g.setBrush(QColor("#48e3ce"));
    g.drawEllipse(origin, k * .07, k * .07);
    g.restore();
}
void saveMap(const Path& path, const Scene& scene, const Config& cfg, const Frame& f) {
    if (std::filesystem::exists(path))
        throw std::runtime_error("Output already exists: " + path.string());
    QImage image(1440, 960, QImage::Format_ARGB32_Premultiplied);
    QPainter p(&image);
    drawMap(p, image.rect(), scene, cfg, f, {true, true, true, true, true});
    p.end();
    if (!image.save(QString::fromStdString(path.string()), "PNG"))
        throw std::runtime_error("Cannot save " + path.string());
}
} // namespace ve
