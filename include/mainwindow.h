// mainwindow.h — Qt GUI layer: real-time spectrum, waterfall and decoded
// telemetry table. Falls back gracefully when built without Qt (see main.cpp).
#pragma once

#include <QMainWindow>
#include <QTimer>
#include <QVector>

#include <complex>
#include <memory>
#include <vector>

#include "uhd_streamer.h"
#include "channel_pipeline.h"

QT_BEGIN_NAMESPACE
class QTableWidget;
class QLabel;
class QComboBox;
class QDoubleSpinBox;
class QSpinBox;
class QSlider;
QT_END_NAMESPACE

// Lightweight custom-painted spectrum/waterfall widget (no external plot lib
// required so the project builds with plain qtbase).
class SpectrumWidget : public QWidget {
    Q_OBJECT
public:
    explicit SpectrumWidget(QWidget* parent = nullptr);
    void set_spectrum(const QVector<double>& freqs_mhz, const QVector<double>& db);
    void push_waterfall_row(const QVector<double>& db);

protected:
    void paintEvent(QPaintEvent*) override;

private:
    QVector<double> freqs_, db_;
    QImage waterfall_;
    int wf_head_ = 0;
};

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    MainWindow(UhdStreamer* streamer, TelemetryQueue* queue,
               std::vector<std::unique_ptr<ChannelPipeline>>* pipelines,
               QWidget* parent = nullptr);

private slots:
    void update_spectrum();   // ~30 fps
    void drain_telemetry();   // ~20 Hz batched table updates
    void restart_stream();

private:
    UhdStreamer* streamer_;
    TelemetryQueue* queue_;
    std::vector<std::unique_ptr<ChannelPipeline>>* pipelines_;

    SpectrumWidget* spectrum_;
    QTableWidget* table_;
    QLabel* status_label_;
    QComboBox* channel_box_;
    QDoubleSpinBox* freq_box_;
    QSpinBox* rate_box_;
    QSlider* gain_slider_;

    QTimer* spec_timer_;
    QTimer* telem_timer_;

    std::vector<std::complex<float>> buf_;
    uint64_t last_record_count_ = 0;
};
