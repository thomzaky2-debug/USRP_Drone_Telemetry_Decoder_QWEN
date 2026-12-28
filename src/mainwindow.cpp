// mainwindow.cpp — Qt GUI implementation (spectrum via FFT, waterfall ring,
// telemetry table fed from the decoder queue).
#include "mainwindow.h"

#include <QApplication>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QGroupBox>
#include <QHeaderView>
#include <QImage>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QSlider>
#include <QSpinBox>
#include <QSplitter>
#include <QTableWidget>
#include <QVBoxLayout>

#include <fftw3.h>

#include <algorithm>
#include <cmath>

// ---------------------------------------------------------------------------
// SpectrumWidget
// ---------------------------------------------------------------------------
SpectrumWidget::SpectrumWidget(QWidget* parent) : QWidget(parent) {
    setMinimumHeight(240);
    waterfall_ = QImage(1024, 240, QImage::Format_RGB32);
    waterfall_.fill(Qt::black);
}

void SpectrumWidget::set_spectrum(const QVector<double>& freqs_mhz,
                                  const QVector<double>& db) {
    freqs_ = freqs_mhz;
    db_ = db;
}

void SpectrumWidget::push_waterfall_row(const QVector<double>& db) {
    if (db.isEmpty()) return;
    // Scroll: copy rows down by one, write new row at top.
    {
        QPainter p(&waterfall_);
        p.drawImage(QPoint(0, 1), waterfall_, waterfall_.rect());
    }
    const int w = std::min(db.size(), waterfall_.width());
    double lo = *std::min_element(db.begin(), db.end());
    double hi = *std::max_element(db.begin(), db.end());
    if (hi - lo < 1.0) hi = lo + 1.0;
    for (int i = 0; i < w; ++i) {
        const double t = std::clamp((db[i] - lo) / (hi - lo), 0.0, 1.0);
        // Simple blue->green->red colormap.
        const int r = static_cast<int>(255 * std::clamp(2.0 * t - 1.0, 0.0, 1.0));
        const int g = static_cast<int>(255 * (t < 0.5 ? 2.0 * t : 2.0 - 2.0 * t));
        const int b = static_cast<int>(255 * std::clamp(1.0 - 2.0 * t, 0.0, 1.0));
        waterfall_.setPixel(i, 0, qRgb(r, g, b));
    }
}

void SpectrumWidget::paintEvent(QPaintEvent*) {
    QPainter p(this);
    const QRect area = rect();
    p.fillRect(area, Qt::black);

    // Waterfall occupies bottom half, spectrum line top half.
    const QRect wf_rect = area.adjusted(0, area.height() / 2, 0, 0);
    p.drawImage(wf_rect, waterfall_);

    if (freqs_.size() >= 2 && freqs_.size() == db_.size()) {
        double lo = *std::min_element(db_.begin(), db_.end());
        double hi = *std::max_element(db_.begin(), db_.end());
        if (hi - lo < 1.0) hi = lo + 1.0;
        const double f0 = freqs_.first(), f1 = freqs_.last();
        QPainterPath path;
        const int n = freqs_.size();
        for (int i = 0; i < n; ++i) {
            const double x = area.left() +
                (freqs_[i] - f0) / (f1 - f0) * area.width();
            const double y = area.top() + (1.0 - (db_[i] - lo) / (hi - lo)) *
                              (area.height() / 2.0);
            if (i == 0) path.moveTo(x, y); else path.lineTo(x, y);
        }
        p.setPen(QPen(QColor(0, 255, 120), 1.2));
        p.drawPath(path);
    }

    p.setPen(Qt::gray);
    p.drawText(area.adjusted(6, 4, -6, -4), Qt::AlignTop | Qt::AlignLeft,
               "Spectrum / Waterfall");
}

// ---------------------------------------------------------------------------
// MainWindow
// ---------------------------------------------------------------------------
MainWindow::MainWindow(UhdStreamer* streamer, TelemetryQueue* queue,
                       std::vector<std::unique_ptr<ChannelPipeline>>* pipelines,
                       QWidget* parent)
    : QMainWindow(parent),
      streamer_(streamer), queue_(queue), pipelines_(pipelines) {
    setWindowTitle("Drone Telemetry Decoder — X440 8-RX Passive Monitor");

    auto* central = new QWidget(this);
    auto* outer = new QVBoxLayout(central);

    // ---- Control bar ------------------------------------------------------
    auto* ctrl = new QGroupBox("Receiver", central);
    auto* grid = new QGridLayout(ctrl);

    grid->addWidget(new QLabel("Channel"), 0, 0);
    channel_box_ = new QComboBox(ctrl);
    for (size_t ch = 0; ch < streamer_->num_channels(); ++ch)
        channel_box_->addItem(QString("RX%1").arg(ch));
    grid->addWidget(channel_box_, 0, 1);

    grid->addWidget(new QLabel("Center MHz"), 0, 2);
    freq_box_ = new QDoubleSpinBox(ctrl);
    freq_box_->setRange(80.0, 6000.0);
    freq_box_->setDecimals(3);
    freq_box_->setValue(streamer_->status().using_uhd ? 2440.0 : 2440.0);
    grid->addWidget(freq_box_, 0, 3);

    grid->addWidget(new QLabel("Rate MS/s"), 0, 4);
    rate_box_ = new QSpinBox(ctrl);
    rate_box_->setRange(1, 100);
    rate_box_->setValue(5);
    grid->addWidget(rate_box_, 0, 5);

    grid->addWidget(new QLabel("Gain dB"), 0, 6);
    gain_slider_ = new QSlider(Qt::Horizontal, ctrl);
    gain_slider_->setRange(0, 76);
    gain_slider_->setValue(30);
    grid->addWidget(gain_slider_, 0, 7);

    auto* apply = new QPushButton("Apply / Restart", ctrl);
    grid->addWidget(apply, 0, 8);
    connect(apply, &QPushButton::clicked, this, &MainWindow::restart_stream);

    outer->addWidget(ctrl);

    // ---- Split view: spectrum above, telemetry table below ----------------
    auto* splitter = new QSplitter(Qt::Vertical, central);
    spectrum_ = new SpectrumWidget(splitter);
    splitter->addWidget(spectrum_);

    table_ = new QTableWidget(0, 5, splitter);
    table_->setHorizontalHeaderLabels(
        {"Time", "Ch", "Freq MHz", "Protocol", "Telemetry"});
    table_->horizontalHeader()->setSectionResizeMode(4, QHeaderView::Stretch);
    table_->verticalHeader()->setVisible(false);
    table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    splitter->addWidget(table_);
    splitter->setSizes({300, 300});
    outer->addWidget(splitter);

    status_label_ = new QLabel("starting...", central);
    outer->addWidget(status_label_);

    setCentralWidget(central);

    // ---- Timers ------------------------------------------------------------
    spec_timer_ = new QTimer(this);
    connect(spec_timer_, &QTimer::timeout, this, &MainWindow::update_spectrum);
    spec_timer_->start(33); // ~30 fps

    telem_timer_ = new QTimer(this);
    connect(telem_timer_, &QTimer::timeout, this, &MainWindow::drain_telemetry);
    telem_timer_->start(50); // 20 Hz batched
}

void MainWindow::restart_stream() {
    // In a full deployment this would stop pipelines + streamer, re-tune the
    // USRP with the new frequency/rate/gain and restart. With the simulator it
    // simply refreshes the status line.
    status_label_->setText(QString("Requested: %1 MHz @ %2 MS/s, gain %3 dB (%4)")
        .arg(freq_box_->value())
        .arg(rate_box_->value())
        .arg(gain_slider_->value())
        .arg(streamer_->is_simulator() ? "SIMULATOR" : "UHD/X440"));
}

void MainWindow::update_spectrum() {
    const int ch = channel_box_->currentIndex();
    const size_t n = streamer_->peek(ch, buf_);
    if (n < 256) return;

    // FFTW plan sized to first-use N; recreate if N changes.
    static fftwf_plan plan = nullptr;
    static size_t plan_n = 0;
    static fftwf_complex* out = nullptr;

    if (!plan || plan_n != n) {
        if (plan) { fftwf_destroy_plan(plan); fftwf_free(out); }
        out = fftwf_alloc_complex(n);
        plan = fftwf_plan_dft_1d(static_cast<int>(n),
                                 reinterpret_cast<fftwf_complex*>(buf_.data()),
                                 out, FFTW_FORWARD, FFTW_ESTIMATE);
        plan_n = n;
    }
    fftwf_execute(plan);

    const double fs = rate_box_->value() * 1e6;
    const double fc = freq_box_->value() * 1e6;
    const size_t half = n / 2;
    QVector<double> freqs(half), mags(half);
    for (size_t i = 0; i < half; ++i) {
        // Shifted so DC is centered: bin k -> freq fc + (k - n/2)*fs/n
        freqs[i] = (fc + (static_cast<double>(i) - half) * fs / n) / 1e6;
        const double re = out[i][0], im = out[i][1];
        mags[i] = 10.0 * std::log10(re * re + im * im + 1e-12);
    }
    spectrum_->set_spectrum(freqs, mags);
    spectrum_->push_waterfall_row(mags);
    spectrum_->update();

    auto st = streamer_->status();
    uint64_t bursts = 0, frames = 0;
    for (auto& pl : *pipelines_) { bursts += pl->bursts_detected(); frames += pl->frames_consumed(); }
    status_label_->setText(QString(
        "%1 | pkts=%2 overflows=%3 | frames=%4 bursts=%5 | telegrams=%6")
        .arg(st.using_uhd ? "UHD/X440" : "SIMULATOR")
        .arg(st.packets_rx).arg(st.overflow_events)
        .arg(frames).arg(bursts).arg(queue_->size()));
}

void MainWindow::drain_telemetry() {
    TelemetryRecord rec;
    int added = 0;
    while (added < 64 && queue_->pop(rec, 0)) {
        const int row = table_->rowCount();
        table_->insertRow(row);
        table_->setItem(row, 0, new QTableWidgetItem(
            QString::number(rec.sample_index)));
        table_->setItem(row, 1, new QTableWidgetItem(
            QString::number(rec.channel)));
        table_->setItem(row, 2, new QTableWidgetItem(
            QString::number(rec.freq_hz / 1e6, 'f', 3)));
        table_->setItem(row, 3, new QTableWidgetItem(
            QString::fromStdString(rec.protocol)));
        table_->setItem(row, 4, new QTableWidgetItem(
            QString::fromStdString(rec.summary)));
        ++added;
    }
    if (table_->rowCount() > 2000) {
        table_->model()->removeRows(0, table_->rowCount() - 2000);
    }
    if (added) table_->scrollToBottom();
}
