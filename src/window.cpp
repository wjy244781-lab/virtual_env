#include "gui.hpp"
#include "ros_bridge.hpp"
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QKeyEvent>
#include <QLabel>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPushButton>
#include <QScrollArea>
#include <QStackedWidget>
#include <QSurfaceFormat>
#include <QTimer>
#include <QVTKOpenGLNativeWidget.h>
#include <algorithm>
#include <chrono>
#include <deque>
#include <iostream>
#include <mutex>
#include <set>
#include <thread>

namespace ve {
using namespace std::chrono_literals;
namespace {
QString n(double v, int digits = 2) {
    return QString::number(v, 'f', digits);
}
QString triple(const Vec& v) {
    return n(v.x()) + "    " + n(v.y()) + "    " + n(v.z());
}

// The simulation owns all mutable sensor state. Only immutable scans and a small
// snapshot are exchanged with the UI. VTK and all widgets stay on the GUI thread.
class Runner {
    Simulator sim;
    TopicBridge* bridge;
    std::mutex mutex;
    Frame latest;
    std::optional<Pose> resetRequest;
    Twist command;
    bool playing = false;
    Time manual{};
    std::string error;
    std::jthread worker;
    void work(std::stop_token token) try {
        using Clock = std::chrono::steady_clock;
        auto deadline = Clock::now();
        Frame f;
        while (!token.stop_requested()) {
            if (bridge) {
                if (!bridge->ok())
                    break;
                if (auto cmd = bridge->poll())
                    move(*cmd);
            }
            bool play;
            std::optional<Pose> reset;
            Twist cmd;
            Time step;
            {
                std::lock_guard guard(mutex);
                reset = resetRequest;
                resetRequest.reset();
                play = playing;
                cmd = command;
                step = manual;
                manual = 0ns;
            }
            if (reset) {
                sim.reset(*reset);
                if (bridge)
                    bridge->reset();
                f = {};
                f.body = *reset;
                f.trail.push_back(f.body.p);
                f.cloud = sim.scanAt(f.body);
                deadline = Clock::now();
            }
            if (!play && step == 0ns && !reset) {
                std::this_thread::sleep_for(3ms);
                deadline = Clock::now();
                continue;
            }
            if (play)
                step = 5ms;
            if (step > 0ns) {
                sim.setVelocity(cmd);
                auto data = sim.step(step);
                if (bridge && bridge->ok())
                    bridge->publish(data);
                f.body = sim.pose();
                f.velocity = sim.velocity();
                f.time = sim.time();
                if (!data.imu.empty())
                    f.imu = data.imu.back();
                if (!data.scans.empty())
                    f.cloud = data.scans.back();
                if ((f.body.p - f.trail.back()).norm() > .025)
                    f.trail.push_back(f.body.p);
                if (f.trail.size() > 5000)
                    f.trail.erase(f.trail.begin(), f.trail.begin() + 500);
            }
            {
                std::lock_guard guard(mutex);
                latest = f;
            }
            if (play) {
                deadline += step;
                if (Clock::now() - deadline > 250ms)
                    deadline = Clock::now();
                std::this_thread::sleep_until(deadline);
            }
        }
    } catch (const std::exception& e) {
        std::lock_guard guard(mutex);
        error = e.what();
    }

public:
    Runner(const Config& c, TopicBridge* topics)
        : sim(c), bridge(topics), resetRequest(c.initial), command(c.command),
          worker([this](std::stop_token t) { work(t); }) {}
    const Scene& scene() const { return sim.scene(); }
    void run(bool go) {
        std::lock_guard g(mutex);
        playing = go;
        if (go)
            manual = 0ns;
    }
    void advance() {
        std::lock_guard g(mutex);
        playing = false;
        manual += 100ms;
    }
    void move(Twist v) {
        std::lock_guard g(mutex);
        command = v;
    }
    void reset(Pose p) {
        std::lock_guard g(mutex);
        playing = false;
        resetRequest = p;
        manual = 0ns;
    }
    Frame snapshot() {
        std::lock_guard g(mutex);
        if (!error.empty())
            throw std::runtime_error(error);
        return latest;
    }
};
class MapWidget : public QWidget {
public:
    using QWidget::QWidget;
    std::function<void(QPainter&)> renderMap;
    std::function<void(double, double)> place;

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter g(this);
        if (renderMap)
            renderMap(g);
    }
    void mousePressEvent(QMouseEvent* e) override {
        if (e->button() == Qt::LeftButton && place)
            place(e->pos().x(), e->pos().y());
    }
};
class Plot : public QWidget {
    std::deque<Imu> data;

public:
    explicit Plot(QWidget* parent) : QWidget(parent) { setMinimumHeight(90); }
    void push(const std::optional<Imu>& s) {
        if (!s) {
            data.clear();
            update();
            return;
        }
        if (!data.empty() && data.back().stamp == s->stamp)
            return;
        if (!data.empty() && data.back().stamp > s->stamp)
            data.clear();
        data.push_back(*s);
        while (!data.empty() && data.front().stamp < s->stamp - 4s)
            data.pop_front();
        update();
    }
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        p.fillRect(rect(), QColor("#111d2b"));
        for (int row = 0; row < 2; ++row) {
            double cy = (row + .5) * height() / 2;
            p.setPen(QColor("#35465c"));
            p.drawLine(0, int(cy), width(), int(cy));
            if (data.empty())
                continue;
            double limit = row ? 1. : 10.;
            for (const auto& m : data)
                limit =
                    std::max(limit, (row ? m.angular_velocity : m.acceleration).cwiseAbs().maxCoeff());
            for (int k = 0; k < 3; ++k) {
                QPolygonF pts;
                for (const auto& m : data) {
                    double x = (1. - seconds(data.back().stamp - m.stamp) / 4.) * (width() - 1);
                    pts << QPointF(x, cy - (row ? m.angular_velocity : m.acceleration)[k] * height() *
                                               .205 / limit);
                }
                p.setPen(
                    QPen(QColor(std::array<const char*, 3>{"#ff917d", "#53dcc7", "#80b5ff"}[k]), 1.6));
                p.drawPolyline(pts);
            }
        }
    }
};
using Fields = std::array<QDoubleSpinBox*, 6>;
class Window final : public QWidget {
    Config cfg;
    Runner runner;
    Frame frame;
    std::unique_ptr<View3D> view;
    MapWidget* map{};
    Plot* plot{};
    QStackedWidget* stack{};
    QLabel *time{}, *pose{}, *rotation{}, *vel{}, *accel{}, *gyro{}, *stats{}, *hint{}, *fps{};
    QPushButton* play{};
    QComboBox* cameras{};
    Fields initial{}, speed{};
    std::set<int> keys;
    Layers layers;
    bool playing = false, dirty = true, resetCam = true;
    int renders = 0;
    QElapsedTimer timer;
    QTimer tick;
    static Vec value(const Fields& src, int i) {
        return {src[i]->value(), src[i + 1]->value(), src[i + 2]->value()};
    }
    static void fill(const Fields& f, Vec p, Vec q) {
        for (int i = 0; i < 6; ++i)
            f[i]->setValue(i < 3 ? p[i] : q[i - 3]);
    }
    Pose startPose() const { return Pose::fromDegrees(value(initial, 0), value(initial, 3)); }
    void syncVelocity() {
        Twist v{value(speed, 0), value(speed, 3)};
        if (!keys.empty()) {
            auto key = [&](int k) -> double { return keys.contains(k) ? 1. : 0.; };
            v.linear = {key(Qt::Key_W) - key(Qt::Key_S), key(Qt::Key_Q) - key(Qt::Key_E),
                        .6 * (key(Qt::Key_R) - key(Qt::Key_F))};
            v.angular = {0, 0, .65 * (key(Qt::Key_A) - key(Qt::Key_D))};
        }
        runner.move(v);
    }
    void run(bool go) {
        if (go != playing) {
            timer.restart();
            renders = 0;
            dirty = true;
        }
        playing = go;
        runner.run(go);
        play->setText(go ? "暂停" : "运行");
        time->setStyleSheet(go ? "color:#61e7c8" : "color:#a2b6cb");
    }
    void stopMotion() {
        keys.clear();
        fill(speed, Vec::Zero(), Vec::Zero());
        syncVelocity();
    }
    void restart() {
        run(false);
        keys.clear();
        syncVelocity();
        runner.reset(startPose());
        setFocus();
        dirty = true;
    }
    void setStart(double x, double y) {
        initial[0]->setValue(x);
        initial[1]->setValue(y);
        restart();
    }
    bool eventFilter(QObject* obj, QEvent* ev) override {
        if (ev->type() == QEvent::ApplicationDeactivate ||
            (obj == this && ev->type() == QEvent::WindowDeactivate)) {
            if (!keys.empty())
                stopMotion();
        }
        if (!isActiveWindow() || (ev->type() != QEvent::KeyPress && ev->type() != QEvent::KeyRelease))
            return QWidget::eventFilter(obj, ev);
        auto* e = static_cast<QKeyEvent*>(ev);
        int k = e->key();
        if (e->modifiers() & (Qt::ControlModifier | Qt::AltModifier | Qt::MetaModifier))
            return false;
        if (k == Qt::Key_Space) {
            if (ev->type() == QEvent::KeyPress && !e->isAutoRepeat())
                run(!playing);
            return true;
        }
        if (k == Qt::Key_Escape) {
            stopMotion();
            run(false);
            return true;
        }
        static const std::set<int> movement{Qt::Key_W, Qt::Key_S, Qt::Key_A, Qt::Key_D,
                                            Qt::Key_R, Qt::Key_F, Qt::Key_Q, Qt::Key_E};
        if (!movement.contains(k))
            return false;
        if (e->isAutoRepeat())
            return true;
        if (ev->type() == QEvent::KeyPress) {
            if (keys.empty())
                stopMotion();
            keys.insert(k);
            syncVelocity();
            run(true);
        } else {
            keys.erase(k);
            syncVelocity();
        }
        return true;
    }
    QGroupBox* fields(Fields& f, QString title, QStringList names) {
        auto* group = new QGroupBox(title);
        auto* grid = new QGridLayout(group);
        grid->setSpacing(5);
        for (int i = 0; i < 6; ++i) {
            auto* w = new QDoubleSpinBox;
            f[i] = w;
            w->setRange(-100000, 100000);
            w->setDecimals(3);
            w->setSingleStep(i >= 3 && &f == &initial ? 5 : .1);
            w->setButtonSymbols(QAbstractSpinBox::NoButtons);
            w->setMinimumWidth(68);
            w->setKeyboardTracking(false);
            grid->addWidget(new QLabel(names[i]), (i / 3) * 2, i % 3);
            grid->addWidget(w, (i / 3) * 2 + 1, i % 3);
        }
        return group;
    }
    void refresh() {
        auto f = runner.snapshot();
        if (!f.cloud)
            return;
        bool changed = frame.time != f.time || frame.cloud != f.cloud;
        if (!dirty && !changed)
            return;
        frame = std::move(f);
        int mode = cameras->currentData().toInt();
        if (mode == 3)
            map->update();
        else if (view)
            view->update(frame, layers, mode, resetCam);
        dirty = false;
        resetCam = false;
        time->setText("T  " + n(seconds(frame.time), 3) + " s");
        pose->setText(triple(frame.body.p));
        rotation->setText(triple(frame.body.degrees()));
        vel->setText(triple(frame.velocity.linear));
        accel->setText(frame.imu ? triple(frame.imu->acceleration) : "—");
        gyro->setText(frame.imu ? triple(frame.imu->angular_velocity) : "—");
        plot->push(frame.imu);
        stats->setText(QString("%1 点    %2 ms / 帧    %3 线  ·  %4 Hz    IMU  %5 Hz")
                           .arg(frame.cloud->points.size())
                           .arg(n(frame.cloud->compute_ms, 1))
                           .arg(cfg.elevation_deg.size())
                           .arg(cfg.scan_hz)
                           .arg(cfg.imu_hz));
        ++renders;
        if (timer.elapsed() >= 700 || !playing) {
            fps->setText(playing ? n(1000. * renders / std::max<qint64>(timer.elapsed(), 1), 0) + " FPS"
                                 : "已暂停");
            renders = 0;
            timer.restart();
        }
    }

public:
    Window(Config c, bool flat, TopicBridge* bridge) : cfg(std::move(c)), runner(cfg, bridge) {
        setWindowTitle("VirtualEnv  ·  " + QString::fromStdString(cfg.scene.filename().string()));
        resize(1360, 850);
        setMinimumSize(930, 620);
        setFocusPolicy(Qt::StrongFocus);
        setStyleSheet(R"(
          QWidget {background:#111b28;color:#e4edf7;font:14px 'Noto Sans CJK SC','WenQuanYi Micro Hei',sans-serif;}
          QLabel {background:transparent;}
          QLabel#brand {font-size:21px;font-weight:600;color:#73ead6;}
          QGroupBox {border:1px solid #304155;border-radius:8px;margin-top:11px;padding-top:11px;}
          QGroupBox::title {subcontrol-origin:margin;left:11px;color:#98b2ce;padding:0 4px;}
          QDoubleSpinBox,QComboBox,QPushButton {border:1px solid #364961;border-radius:5px;background:#1d2d41;padding:5px 8px;}
          QDoubleSpinBox:focus {border-color:#66d9c5;}
          QPushButton:hover {background:#305072;}
          QPushButton#go {background:#67ddc5;color:#082924;font-weight:600;min-width:56px;}
          QPushButton#go:hover {background:#91f0dc;}
          QScrollArea {border:0px;} QScrollBar:vertical {width:9px;}
          QCheckBox {spacing:6px;}
        )");
        auto* root = new QVBoxLayout(this);
        root->setSpacing(11);
        root->setContentsMargins(16, 12, 16, 12);
        auto button = [&](const QString& s, auto cb) {
            auto* b = new QPushButton(s);
            connect(b, &QPushButton::clicked, this, cb);
            return b;
        };
        auto* top = new QHBoxLayout;
        auto* brand = new QLabel("VirtualEnv");
        brand->setObjectName("brand");
        top->addWidget(brand);
        auto* name = new QLabel(QString::fromStdString(cfg.scene.stem().string()));
        name->setMaximumWidth(140);
        top->addSpacing(8);
        top->addWidget(name);
        top->addStretch();
        time = new QLabel("T  0.000 s");
        time->setMinimumWidth(108);
        top->addWidget(time);
        cameras = new QComboBox;
        if (!flat)
            cameras->addItem("自由视角", 0);
        cameras->addItem("俯视地图", 3);
        if (!flat) {
            cameras->addItem("跟随视角", 1);
            cameras->addItem("第一人称", 2);
        }
        top->addWidget(cameras);
        play = button("运行", [this] { run(!playing); });
        play->setObjectName("go");
        top->addWidget(play);
        top->addWidget(button("步进 0.1 s", [this] {
            run(false);
            runner.advance();
        }));
        top->addWidget(button("复位", [this] { restart(); }));
        top->addWidget(button("保存点云", [this] {
            if (!frame.cloud)
                return;
            auto scan = frame.cloud;
            auto name = QFileDialog::getSaveFileName(
                this, "保存当前帧", "cloud_" + QString::number(scan->start.count()) + ".pcd",
                "PCD (*.pcd)");
            if (name.isEmpty())
                return;
            try {
                writeCloud(*scan, name.toStdString());
                hint->setText("已保存  " + QFileInfo(name).fileName());
            } catch (const std::exception& e) {
                QMessageBox::warning(this, "保存失败", e.what());
            }
        }));
        root->addLayout(top);
        auto* mid = new QHBoxLayout;
        root->addLayout(mid, 1);
        auto* left = new QVBoxLayout;
        mid->addLayout(left, 1);
        stack = new QStackedWidget;
        left->addWidget(stack, 1);
        map = new MapWidget;
        stack->addWidget(map);
        map->renderMap = [this](QPainter& g) {
            drawMap(g, map->rect(), runner.scene(), cfg, frame, layers);
        };
        map->place = [this](double x, double y) {
            Vec lo = runner.scene().lower().cwiseMin(frame.body.p - Vec(1, 1, 0)),
                hi = runner.scene().upper().cwiseMax(frame.body.p + Vec(1, 1, 0));
            double k =
                std::min(map->width() * .94 / (hi.x() - lo.x()), map->height() * .88 / (hi.y() - lo.y()));
            setStart((x - map->rect().center().x()) / k + (lo.x() + hi.x()) * .5,
                     (map->rect().center().y() - y) / k + (lo.y() + hi.y()) * .5);
        };
        if (!flat) {
            view = std::make_unique<View3D>(stack, runner.scene(), cfg);
            stack->addWidget(view->widget());
            view->place = [this](double x, double y) { setStart(x, y); };
            stack->setCurrentWidget(view->widget());
        }
        auto* options = new QHBoxLayout;
        auto layer = [&](QString label, bool& enabled) {
            auto* box = new QCheckBox(label);
            box->setChecked(enabled);
            options->addWidget(box);
            connect(box, &QCheckBox::toggled, this, [this, &enabled](bool v) {
                enabled = v;
                dirty = true;
            });
        };
        layer("环境", layers.environment);
        layer("点云", layers.points);
        layer("射线", layers.rays);
        layer("轨迹", layers.trail);
        layer("网格", layers.grid);
        options->addStretch();
        if (!flat)
            options->addWidget(button("视角复原", [this] {
                cameras->setCurrentIndex(0);
                resetCam = dirty = true;
            }));
        left->addLayout(options);
        hint = new QLabel;
        hint->setStyleSheet("color:#98afca;font-size:13px;");
        hint->setWordWrap(true);
        left->addWidget(hint);
        auto cameraChanged = [this] {
            bool overhead = cameras->currentData().toInt() == 3;
            stack->setCurrentWidget(overhead ? static_cast<QWidget*>(map) : view->widget());
            hint->setText(overhead ? "点击地图设置起点   ·   蓝色为车体，青色为命中点，橙色为轨迹"
                                   : "左键旋转   ·   中键平移   ·   滚轮缩放   ·   Ctrl + 左键设置起点");
            resetCam = dirty = true;
        };
        connect(cameras, qOverload<int>(&QComboBox::currentIndexChanged), this,
                [cameraChanged](int) { cameraChanged(); });
        cameraChanged();
        auto* side = new QWidget;
        auto* scroll = new QScrollArea;
        scroll->setWidgetResizable(true);
        scroll->setFixedWidth(325);
        scroll->setWidget(side);
        mid->addWidget(scroll);
        auto* panels = new QVBoxLayout(side);
        panels->setContentsMargins(8, 0, 3, 0);
        auto* telemetry = new QGroupBox("实时状态  ·  世界坐标系");
        auto* form = new QFormLayout(telemetry);
        auto add = [&](QString name, QLabel*& field) {
            field = new QLabel("—");
            field->setStyleSheet("color:#84e6d7");
            form->addRow(name, field);
        };
        add("XYZ   m", pose);
        add("RPY   °", rotation);
        add("机身速度", vel);
        panels->addWidget(telemetry);
        auto* pos = fields(initial, "起始位姿  ·  m / °", {"X", "Y", "Z", "Roll", "Pitch", "Yaw"});
        fill(initial, cfg.initial.p, cfg.initial.degrees());
        static_cast<QGridLayout*>(pos->layout())
            ->addWidget(button("应用位姿并重新扫描", [this] { restart(); }), 4, 0, 1, 3);
        panels->addWidget(pos);
        auto* cmd = fields(speed, "机身速度命令  ·  m/s / rad/s", {"Vx", "Vy", "Vz", "ωx", "ωy", "ωz"});
        fill(speed, cfg.command.linear, cfg.command.angular);
        for (auto* s : speed)
            connect(s, qOverload<double>(&QDoubleSpinBox::valueChanged), this,
                    [this](double) { syncVelocity(); });
        auto* cmds = static_cast<QGridLayout*>(cmd->layout());
        cmds->addWidget(button("转弯演示",
                               [this] {
                                   fill(speed, {1.2, 0, 0}, {0, 0, .45});
                                   syncVelocity();
                                   run(true);
                               }),
                        4, 0, 1, 2);
        cmds->addWidget(button("停车", [this] { stopMotion(); }), 4, 2);
        panels->addWidget(cmd);
        auto* sensor = new QGroupBox("IMU  ·  最近 4 秒");
        form = new QFormLayout(sensor);
        add("比力 m/s²", accel);
        add("角速 rad/s", gyro);
        plot = new Plot(sensor);
        form->addRow(plot);
        form->addRow(new QLabel("<font color='#ff917d'>X</font>　<font color='#53dcc7'>Y</font>　<font "
                                "color='#80b5ff'>Z</font>　　 上图比力  /  下图角速"));
        panels->addWidget(sensor);
        auto* help = new QLabel("W/S 前后　A/D 转向　Q/E 左右\nR/F 升降　空格 暂停　Esc 停车并暂停");
        help->setStyleSheet("color:#99b0c9;font-size:13px;");
        panels->addWidget(help);
        panels->addStretch();
        auto* bottom = new QHBoxLayout;
        root->addLayout(bottom);
        stats = new QLabel("正在计算初始点云…");
        bottom->addWidget(stats);
        bottom->addStretch();
        fps = new QLabel;
        bottom->addWidget(fps);
        frame.body = cfg.initial;
        if (bridge) {
            setWindowTitle(windowTitle() + "  ·  ROS 2");
            run(true);
        }
        connect(&tick, &QTimer::timeout, this, [this, bridge] {
            if (bridge && !bridge->ok()) {
                close();
                return;
            }
            try {
                refresh();
            } catch (const std::exception& e) {
                tick.stop();
                QMessageBox::critical(this, "仿真错误", e.what());
            }
        });
        qApp->installEventFilter(this);
        tick.setTimerType(Qt::PreciseTimer);
        timer.start();
        tick.start(16);
    }
    ~Window() override {
        tick.stop();
        qApp->removeEventFilter(this);
    }
    void check(const Path& file) {
        layers.rays = true;
        fill(speed, {1.2, 0, 0}, {0, 0, .45});
        syncVelocity();
        run(true);
        QTimer::singleShot(1800, this, [this, file] {
            bool ok = frame.time > 0ns && frame.imu && frame.cloud && !frame.cloud->points.empty() &&
                      !std::filesystem::exists(file) &&
                      grab().save(QString::fromStdString(file.string()), "PNG");
            qApp->exit(ok ? 0 : 2);
        });
    }
};
} // namespace
int desktop(int& argc, char** argv, const Config& c, bool mapOnly, const Path& check,
            TopicBridge* bridge) {
    if (!check.empty())
        qputenv("QT_QPA_PLATFORM", "offscreen");
    if (!mapOnly)
        QSurfaceFormat::setDefaultFormat(QVTKOpenGLNativeWidget::defaultFormat());
    QApplication app(argc, argv);
    Window window(c, mapOnly, bridge);
    window.show();
    if (!check.empty())
        window.check(check);
    return app.exec();
}
} // namespace ve
