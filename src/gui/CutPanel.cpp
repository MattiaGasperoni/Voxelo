#include "gui/CutPanel.h"

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSlider>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

CutPanel::CutPanel(QWidget* parent) : QDockWidget(tr("Piano di taglio"), parent)
{
    setObjectName("CutPanel");
    setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);

    auto* body = new QWidget(this);
    auto* layout = new QVBoxLayout(body);

    // --- Elenco dei piani
    list_ = new QListWidget(body);
    list_->setMaximumHeight(96);
    layout->addWidget(list_);

    auto* listButtons = new QHBoxLayout;
    addBtn_ = new QPushButton(tr("+ Aggiungi"), body);
    removeBtn_ = new QPushButton(tr("− Rimuovi"), body);
    listButtons->addWidget(addBtn_);
    listButtons->addWidget(removeBtn_);
    layout->addLayout(listButtons);

    // --- Posizione (origine del piano)
    auto* originBox = new QGroupBox(tr("Posizione del piano"), body);
    auto* originForm = new QFormLayout(originBox);
    ox_ = makeRow(originForm, "X", originBox);
    oy_ = makeRow(originForm, "Y", originBox);
    oz_ = makeRow(originForm, "Z", originBox);
    layout->addWidget(originBox);

    // --- Inclinazione (angoli in gradi)
    auto* angleBox = new QGroupBox(tr("Inclinazione (gradi)"), body);
    auto* angleForm = new QFormLayout(angleBox);
    pitch_ = makeRow(angleForm, "Pitch", angleBox);
    yaw_ = makeRow(angleForm, "Yaw", angleBox);
    roll_ = makeRow(angleForm, "Roll", angleBox);
    for (const Row& r : {pitch_, yaw_, roll_}) {
        configureRow(r, -180.0, 180.0);
        r.spin->setDecimals(1);
        r.spin->setSingleStep(1.0);
    }
    layout->addWidget(angleBox);

    // --- Lato da mantenere
    invert_ = new QCheckBox(tr("Inverti il lato da mantenere"), body);
    layout->addWidget(invert_);
    auto* hint = new QLabel(tr("La freccia verde indica il lato che viene mantenuto."), body);
    hint->setWordWrap(true);
    hint->setStyleSheet("color: #8a93a6;");
    layout->addWidget(hint);

    layout->addStretch();

    // --- Azioni
    auto* applyBtn = new QPushButton(tr("Applica taglio"), body);
    applyBtn->setDefault(true);
    auto* cancelBtn = new QPushButton(tr("Annulla"), body);
    auto* actions = new QHBoxLayout;
    actions->addWidget(applyBtn);
    actions->addWidget(cancelBtn);
    layout->addLayout(actions);

    setWidget(body);
    setMinimumWidth(300);

    // --- Collegamenti
    connect(list_, &QListWidget::currentRowChanged, this, &CutPanel::onRowChanged);
    connect(addBtn_, &QPushButton::clicked, this, [this] {
        planes_.push_back(defaultPlane());
        current_ = static_cast<int>(planes_.size()) - 1;
        refreshList();
        loadFromPlane();
        emitChanged();
    });
    connect(removeBtn_, &QPushButton::clicked, this, [this] {
        if (planes_.size() <= 1 || current_ < 0) return;
        planes_.erase(planes_.begin() + current_);
        current_ = std::min(current_, static_cast<int>(planes_.size()) - 1);
        refreshList();
        loadFromPlane();
        emitChanged();
    });
    for (const Row& r : {ox_, oy_, oz_, pitch_, yaw_, roll_})
        connect(r.spin, &QDoubleSpinBox::valueChanged, this, &CutPanel::onEdited);
    connect(invert_, &QCheckBox::toggled, this, &CutPanel::onEdited);

    connect(applyBtn, &QPushButton::clicked, this, [this] { emit applyRequested(planes_); });
    connect(cancelBtn, &QPushButton::clicked, this, &QWidget::hide);
}

// Una riga "slider + casella numerica" sincronizzate. Lo slider scorre l'intervallo
// [minimum, maximum] della casella, che puo' cambiare (vedi configureRow).
CutPanel::Row CutPanel::makeRow(QFormLayout* form, const QString& label, QWidget* parent)
{
    Row r;
    auto* rowWidget = new QWidget(parent);
    auto* h = new QHBoxLayout(rowWidget);
    h->setContentsMargins(0, 0, 0, 0);

    r.slider = new QSlider(Qt::Horizontal, rowWidget);
    r.slider->setRange(0, 1000);
    r.spin = new QDoubleSpinBox(rowWidget);
    r.spin->setKeyboardTracking(false); // aggiorna con Invio o perdendo il focus, non a ogni cifra
    r.spin->setFixedWidth(96);
    h->addWidget(r.slider, 1);
    h->addWidget(r.spin);

    QSlider* slider = r.slider;
    QDoubleSpinBox* spin = r.spin;
    // slider -> casella
    connect(slider, &QSlider::valueChanged, spin, [spin](int v) {
        spin->setValue(spin->minimum() + (spin->maximum() - spin->minimum()) * v / 1000.0);
    });
    // casella -> slider (senza rimbalzo)
    connect(spin, &QDoubleSpinBox::valueChanged, slider, [r](double) { syncSlider(r); });

    form->addRow(label, rowWidget);
    return r;
}

// Posiziona lo slider in base al valore corrente della casella, senza emettere segnali
void CutPanel::syncSlider(const Row& row)
{
    const double span = row.spin->maximum() - row.spin->minimum();
    const int pos = span > 0.0
        ? static_cast<int>(std::lround((row.spin->value() - row.spin->minimum()) / span * 1000.0))
        : 0;
    const QSignalBlocker block(row.slider);
    row.slider->setValue(pos);
}

void CutPanel::configureRow(const Row& row, double lo, double hi)
{
    if (hi - lo < 1e-9) hi = lo + 1.0;
    const double span = hi - lo;
    // Decimali sufficienti perche' la casella sia piu' fine dello slider
    const int decimals = std::clamp(static_cast<int>(std::ceil(-std::log10(span / 2000.0))), 2, 9);

    {
        const QSignalBlocker block(row.spin);
        row.spin->setDecimals(decimals);
        row.spin->setRange(lo, hi);
        row.spin->setSingleStep(span / 200.0);
    }
    // Il nuovo intervallo cambia la posizione dello slider anche a valore invariato
    syncSlider(row);
}

voxelo::CutPlane CutPanel::defaultPlane() const
{
    voxelo::CutPlane p;
    p.origin = bounds_.center().cast<double>();
    return p;
}

void CutPanel::start(const voxelo::BoundingBox& bounds)
{
    bounds_ = bounds;

    // L'origine puo' muoversi nel box della nuvola, con un 10% di margine
    const Eigen::Vector3f margin = 0.1f * bounds.size();
    const Eigen::Vector3f lo = bounds.min - margin;
    const Eigen::Vector3f hi = bounds.max + margin;
    configureRow(ox_, lo.x(), hi.x());
    configureRow(oy_, lo.y(), hi.y());
    configureRow(oz_, lo.z(), hi.z());

    planes_.assign(1, defaultPlane());
    current_ = 0;
    refreshList();
    loadFromPlane();
    emitChanged();
}

void CutPanel::refreshList()
{
    {
        const QSignalBlocker block(list_);
        list_->clear();
        for (std::size_t i = 0; i < planes_.size(); ++i) list_->addItem(tr("Piano %1").arg(i + 1));
        list_->setCurrentRow(current_);
    }
    removeBtn_->setEnabled(planes_.size() > 1);
}

// piano -> widget
void CutPanel::loadFromPlane()
{
    if (current_ < 0 || current_ >= static_cast<int>(planes_.size())) return;
    const voxelo::CutPlane& p = planes_[static_cast<std::size_t>(current_)];

    loading_ = true;
    ox_.spin->setValue(p.origin.x());
    oy_.spin->setValue(p.origin.y());
    oz_.spin->setValue(p.origin.z());
    pitch_.spin->setValue(p.pitchDeg);
    yaw_.spin->setValue(p.yawDeg);
    roll_.spin->setValue(p.rollDeg);
    invert_->setChecked(!p.keepPositive);
    loading_ = false;

    for (const Row& r : {ox_, oy_, oz_, pitch_, yaw_, roll_}) syncSlider(r);
}

// widget -> piano (modifica dell'utente)
void CutPanel::onEdited()
{
    if (loading_ || current_ < 0 || current_ >= static_cast<int>(planes_.size())) return;
    voxelo::CutPlane& p = planes_[static_cast<std::size_t>(current_)];

    p.origin = Eigen::Vector3d(ox_.spin->value(), oy_.spin->value(), oz_.spin->value());
    p.pitchDeg = pitch_.spin->value();
    p.yawDeg = yaw_.spin->value();
    p.rollDeg = roll_.spin->value();
    p.keepPositive = !invert_->isChecked();
    emitChanged();
}

void CutPanel::onRowChanged(int row)
{
    if (row < 0 || row >= static_cast<int>(planes_.size())) return;
    current_ = row;
    loadFromPlane();
    emitChanged();
}

void CutPanel::emitChanged()
{
    emit planesChanged(planes_, current_);
}
