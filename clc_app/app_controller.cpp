#include "app_controller.hpp"
#include "app_logging.hpp"

#include <QMetaObject>
#include <QPointF>
#include <QVariantMap>
#include <QSet>
#include <QtEndian>
#include <QUrlQuery>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <filesystem>
#include <optional>

#include <clc/linalg.hpp>

#include <opencv2/imgcodecs.hpp>

#include <QFileDialog>
#include <QFileInfo>
#include <QFile>
#include <QSaveFile>
#include <QDir>
#include <QUuid>
#include <QStandardPaths>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QCryptographicHash>
#include <QJsonDocument>
#include <QJsonObject>
#include <camera/create_camera.hpp>

#include <clc_core/calibration_providers.hpp>
#include <clc_core/calibration_service.hpp>
#include <clc_core/automatic_alignment.hpp>
#include <clc_core/camera_intrinsics_io.hpp>
#include <clc_core/colormap.hpp>
#include <clc_core/dataset_util.hpp>
#include <clc_core/fusion_service.hpp>
#include <clc_core/nid_cloud_prep.hpp>
#include <clc_core/pcd_io.hpp>
#include <clc_core/point_color_model.hpp>
#include <clc_core/range_image.hpp>
#include <clc_core/scan_geometry.hpp>

#include <psiviz/point_cloud_item.hpp>

// File-local helpers for QVariant/QML geometry and display images (not exposed to QML).

namespace {

QString defaultAutomaticModelDirectory() {
  return QDir(QStandardPaths::writableLocation(QStandardPaths::GenericDataLocation))
      .filePath(QStringLiteral("camera_lidar_calibration/models/bukuroo-1c577ac"));
}

QImage loadCameraPreview(const QString& path) {
  if (path.isEmpty()) return {};
  return QImage(path).convertToFormat(QImage::Format_RGB888);
}

// These fields declare the full raster size in the same bytes OpenCV decodes.
QSize projectionImageSize(const QByteArray& encoded) {
  const auto* data = reinterpret_cast<const uchar*>(encoded.constData());
  const auto size = encoded.size();
  const auto dimensions = [](quint32 width, quint32 height) {
    if (width > std::numeric_limits<int>::max() || height > std::numeric_limits<int>::max()) return QSize();
    return QSize(static_cast<int>(width), static_cast<int>(height));
  };
  if (size >= 33 && encoded.startsWith("\x89PNG\r\n\x1a\n") &&
      qFromBigEndian<quint32>(data + 8) == 13 && std::memcmp(data + 12, "IHDR", 4) == 0) {
    return dimensions(qFromBigEndian<quint32>(data + 16), qFromBigEndian<quint32>(data + 20));
  }
  if (size >= 26 && encoded.startsWith("BM")) {
    const auto header_size = qFromLittleEndian<quint32>(data + 14);
    if (header_size == 12) {
      return dimensions(qFromLittleEndian<quint16>(data + 18), qFromLittleEndian<quint16>(data + 20));
    }
    if (header_size >= 40 && header_size <= size - 14) {
      const auto width = qFromLittleEndian<quint32>(data + 18);
      const auto height = qFromLittleEndian<qint32>(data + 22);
      return dimensions(width, static_cast<quint32>(std::abs(static_cast<qint64>(height))));
    }
  }
  if (size >= 4 && data[0] == 0xff && data[1] == 0xd8) {
    qsizetype offset = 2;
    while (offset < size && data[offset++] == 0xff) {
      while (offset < size && data[offset] == 0xff) ++offset;
      if (size - offset < 3) break;
      const auto marker = data[offset++];
      if (marker == 0xda || marker == 0xd9 || marker == 0xd8 || marker == 0x00 ||
          (marker >= 0xd0 && marker <= 0xd7)) break;
      if (marker == 0x01) continue;
      const auto length = qFromBigEndian<quint16>(data + offset);
      if (length < 2 || length > size - offset) break;
      if (marker >= 0xc0 && marker <= 0xcf && marker != 0xc4 && marker != 0xc8 && marker != 0xcc) {
        if (length < 8) break;
        return dimensions(qFromBigEndian<quint16>(data + offset + 5),
                          qFromBigEndian<quint16>(data + offset + 3));
      }
      offset += length;
    }
  }
  if (size >= 8 && (encoded.startsWith("II") || encoded.startsWith("MM"))) {
    const bool little_endian = data[0] == 'I';
    const auto read16 = [&](qsizetype offset) {
      return little_endian ? qFromLittleEndian<quint16>(data + offset) : qFromBigEndian<quint16>(data + offset);
    };
    const auto read32 = [&](qsizetype offset) {
      return little_endian ? qFromLittleEndian<quint32>(data + offset) : qFromBigEndian<quint32>(data + offset);
    };
    const auto read64 = [&](qsizetype offset) {
      return little_endian ? qFromLittleEndian<quint64>(data + offset) : qFromBigEndian<quint64>(data + offset);
    };
    const auto magic = read16(2);
    const bool big_tiff = magic == 43;
    if (magic != 42 && !(big_tiff && size >= 16 && read16(4) == 8 && read16(6) == 0)) return {};
    const qsizetype count_size = big_tiff ? 8 : 2;
    const qsizetype entry_size = big_tiff ? 20 : 12;
    const auto directory = big_tiff ? read64(8) : read32(4);
    if (directory < (big_tiff ? 16 : 8) || directory > static_cast<quint64>(size - count_size)) return {};
    const auto count = big_tiff ? read64(directory) : read16(directory);
    qsizetype offset = static_cast<qsizetype>(directory) + count_size;
    if (count > static_cast<quint64>((size - offset) / entry_size)) return {};
    quint32 width = 0;
    quint32 height = 0;
    for (quint64 i = 0; i < count; ++i, offset += entry_size) {
      const auto tag = read16(offset);
      if (tag != 256 && tag != 257) continue;
      auto& dimension = tag == 256 ? width : height;
      const auto type = read16(offset + 2);
      const auto values = big_tiff ? read64(offset + 4) : read32(offset + 4);
      if (dimension != 0 || values != 1) return {};
      const auto value_offset = offset + (big_tiff ? 12 : 8);
      if (type == 3) dimension = read16(value_offset);
      else if (type == 4) dimension = read32(value_offset);
      else return {};
      if (dimension == 0) return {};
    }
    return dimensions(width, height);
  }
  return {};
}

/// Parse a QPointF from QVariant (point type or {x,y} map).
std::optional<QPointF> variantToPoint(const QVariant &value) {
  if (value.canConvert<QPointF>()) {
    return value.toPointF();
  }
  const QVariantMap map = value.toMap();
  if (map.contains(QLatin1String("x")) && map.contains(QLatin1String("y"))) {
    return QPointF(map.value(QLatin1String("x")).toDouble(),
                   map.value(QLatin1String("y")).toDouble());
  }
  return std::nullopt;
}

/// Build a clc polygon from QML vertex list (skips invalid entries).
clc::Polygon2f polygonFromVariantList(const QVariantList &native_vertices) {
  clc::Polygon2f polygon;
  for (const QVariant &v : native_vertices) {
    const auto point = variantToPoint(v);
    if (!point.has_value()) {
      continue;
    }
    polygon.vertices.push_back(
        {static_cast<float>(point->x()), static_cast<float>(point->y())});
  }
  return polygon;
}

QVariantList mat4dToPoseMatrix(const clc::Mat4d& T) {
  QVariantList out;
  for (int c = 0; c < 4; ++c) {
    for (int r = 0; r < 4; ++r) {
      out.append(T(r, c));
    }
  }
  return out;
}

clc::Mat4f mat4dToMat4f(const clc::Mat4d& T) {
  clc::Mat4f m;
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      m(r, c) = static_cast<float>(T(r, c));
    }
  }
  return m;
}

/// Apply JET colormap and optional vertical stretch for the range-image QML item.
QImage rangeImageToDisplay(const clc::RangeImage &image,
                           clc::RangeImageChannel channel, float min_v,
                           float max_v, double y_stretch) {
  if (image.width <= 0 || image.height <= 0) {
    return {};
  }
  const std::vector<float> &values =
      channel == clc::RangeImageChannel::Range ? image.range : image.intensity;
  if (values.empty()) {
    return {};
  }
  std::vector<std::uint8_t> rgb;
  if (channel == clc::RangeImageChannel::Range) {
    clc::colormap_jet_range(values, min_v, max_v, rgb);
  } else {
    clc::colormap_jet(values, min_v, max_v, rgb);
  }
  QImage out(image.width, image.height, QImage::Format_RGB888);
  if (static_cast<int>(rgb.size()) == image.width * image.height * 3) {
    const std::size_t row_bytes = static_cast<std::size_t>(image.width) * 3;
    for (int y = 0; y < image.height; ++y) {
      std::memcpy(out.scanLine(y), rgb.data() + static_cast<std::size_t>(y) * row_bytes, row_bytes);
    }
  }
  if (y_stretch > 0.0 && !qFuzzyCompare(y_stretch, 1.0)) {
    const int out_h =
        std::max(1, static_cast<int>(std::lround(
                        static_cast<double>(image.height) * y_stretch)));
    out = out.scaled(image.width, out_h, Qt::IgnoreAspectRatio,
                     Qt::FastTransformation);
  }
  return out;
}

/// Largest finite value in a channel, or 1.0 if empty (default colormap max).
float autoMaxValue(const std::vector<float> &values) {
  float max_v = 0.f;
  for (float v : values) {
    if (std::isfinite(v)) {
      max_v = std::max(max_v, v);
    }
  }
  return max_v > 0.f ? max_v : 1.f;
}

/// Return absolute directory path (if `path` is a file, use its parent folder).
QString normalizedDirectoryPath(const QString &path) {
  if (path.isEmpty()) {
    return path;
  }
  QFileInfo info(path);
  if (info.isDir()) {
    return info.absoluteFilePath();
  }
  return info.absolutePath();
}

/// Normalize a user-selected path to an absolute file or directory for PCD catalog logic.
QString normalizedPcdPath(const QString &path) {
  if (path.isEmpty()) {
    return path;
  }
  const QFileInfo info(path);
  if (info.isFile()) {
    return info.absoluteFilePath();
  }
  if (info.isDir()) {
    return info.absoluteFilePath();
  }
  if (path.endsWith(QStringLiteral(".pcd"), Qt::CaseInsensitive)) {
    return info.absoluteFilePath();
  }
  return info.absoluteFilePath();
}

/// Native file dialog for choosing one .pcd scan.
QString pickPcdFileDialog(const QString &title, const QString &start_path) {
  const QFileInfo start_info(start_path);
  QString dialog_start = normalizedDirectoryPath(start_path);
  if (start_info.isFile()) {
    dialog_start = start_info.absoluteFilePath();
  }
  return QFileDialog::getOpenFileName(
      nullptr, title, dialog_start,
      QStringLiteral("PCD files (*.pcd);;All files (*)"));
}

/// Native folder dialog for a directory of structured scans.
QString pickPcdFolderDialog(const QString &title, const QString &start_path) {
  return QFileDialog::getExistingDirectory(nullptr, title,
                                           normalizedDirectoryPath(start_path));
}

QString registrationTypeLabel(vlcal::RegistrationType type) {
  if (type == vlcal::RegistrationType::NID_NELDER_MEAD) {
    return QStringLiteral("NID_NELDER_MEAD");
  }
  if (type == vlcal::RegistrationType::NID_BFGS) {
    return QStringLiteral("NID_BFGS");
  }
  return QStringLiteral("unknown");
}

/// Emit one structured line describing a calibration dataset row.
void logDatasetCatalogEntry(int index, const clc::DatasetEntry &ds,
                            const QString &action) {
  qCInfo(lcClcDataset).noquote()
      << QStringLiteral("%1 dataset[%2] id=%3 ready=%4 fusion_complete=%5 "
                        "scans=%6 image=%7 lidar=%8 fused_pcd=%9 "
                        "correspondences=%10")
             .arg(action)
             .arg(index)
             .arg(QString::fromStdString(ds.id))
             .arg(clc::dataset_ready(ds) ? QStringLiteral("yes")
                                         : QStringLiteral("no"))
             .arg(ds.fusion_complete ? QStringLiteral("yes")
                                     : QStringLiteral("no"))
             .arg(static_cast<int>(ds.pcd_paths.size()))
             .arg(QString::fromStdString(ds.image_path))
             .arg(QString::fromStdString(ds.cloud_directory))
             .arg(QString::fromStdString(ds.fused_cloud_path))
             .arg(static_cast<int>(ds.correspondences.size()));
}

/// Summarize frames passed into NID after `buildAlignmentInput` succeeds.
void logAlignmentOptimizationInput(const clc::AlignmentInput &input,
                                   int skipped_not_ready) {
  qCInfo(lcClcOptimization).noquote()
      << QStringLiteral(
             "alignment input: frames=%1 skipped_not_ready=%2 camera_model=%3 "
             "registration=%4 init_T_camera_lidar=[%5,%6,%7]")
             .arg(static_cast<int>(input.images.size()))
             .arg(skipped_not_ready)
             .arg(input.camera ? QStringLiteral("yes") : QStringLiteral("no"))
             .arg(registrationTypeLabel(input.params.registration_type))
             .arg(input.init_T_camera_lidar(0, 3), 0, 'g', 6)
             .arg(input.init_T_camera_lidar(1, 3), 0, 'g', 6)
             .arg(input.init_T_camera_lidar(2, 3), 0, 'g', 6);
  for (std::size_t i = 0; i < input.images.size(); ++i) {
    const cv::Mat &img = input.images[i];
    const auto &cloud = input.clouds[i];
    const std::size_t points =
        cloud ? static_cast<std::size_t>(cloud->size()) : 0U;
    qCInfo(lcClcOptimization).noquote()
        << QStringLiteral("  frame[%1] image=%2x%3 cloud_points=%4")
               .arg(static_cast<int>(i))
               .arg(img.cols)
               .arg(img.rows)
               .arg(static_cast<qulonglong>(points));
  }
}

} // namespace

bool AppController::LinkedImageFile::operator==(const LinkedImageFile& other) const {
  return path == other.path && modified == other.modified && metadata_changed == other.metadata_changed &&
         size == other.size && readable == other.readable;
}

struct AppController::LinkedProjectionCache {
  struct Request {
    QVector<float> positions;
    clc::CameraIntrinsics intrinsics;
    clc::Mat4d camera_from_lidar;
    clc::RecordingEntry recording;
    std::vector<clc::DatasetEntry> datasets;
    std::vector<LinkedImageFile> files;
    std::uint64_t image_revision;
  };

  struct Result {
    QVector<float> rgb;
    std::vector<std::uint8_t> assigned;
    QStringList errors;
    std::vector<LinkedFrustumImage> frustum_images;
  };

  Result project(const Request& request, const std::atomic<bool>& cancelled);

  std::uint64_t image_revision = 0;
  std::vector<LinkedImageFile> files;
  std::vector<cv::Mat> images;
};

AppController::LinkedProjectionCache::Result AppController::LinkedProjectionCache::project(
    const Request& request, const std::atomic<bool>& cancelled) {
  constexpr std::size_t image_budget = 128 * 1024 * 1024;
  constexpr std::size_t point_chunk = 65536;

  Result result;
  struct Source {
    const clc::DatasetEntry* dataset;
    clc::Mat4d cloud_from_lidar;
    clc::Mat4d camera_from_cloud;
  };
  std::vector<Source> sources;
  std::vector<LinkedImageFile> requested_files;
  for (std::size_t i = 0; i < request.datasets.size(); ++i) {
    if (cancelled.load()) return {};
    const auto& dataset = request.datasets[i];
    const QString id = QString::fromStdString(dataset.id);
    clc::Mat4d world_from_lidar;
    std::string error;
    if (!AppController::recordingDatasetPose(dataset, request.recording, world_from_lidar, error)) {
      result.errors << QStringLiteral("%1: %2").arg(id, QString::fromStdString(error));
      continue;
    }
    requested_files.push_back(request.files[i]);
    sources.push_back({&dataset, world_from_lidar,
                       clc::multiply(request.camera_from_lidar, clc::inverseRigid(world_from_lidar))});
  }

  const bool reuse = image_revision == request.image_revision && files == requested_files &&
                     images.size() == requested_files.size();
  if (!reuse) {
    files.clear();
    images.clear();
    image_revision = request.image_revision;
  }

  std::vector<float> rgb(request.positions.size(), 0.f);
  const std::size_t point_count = request.positions.size() / 3;
  result.assigned.resize(point_count, 0);
  const auto camera = request.intrinsics.intrinsics.empty() ? nullptr :
      camera::create_camera(request.intrinsics.model, request.intrinsics.intrinsics,
                            request.intrinsics.distortion_coeffs);
  if (!camera || sources.empty()) {
    if (!camera) result.errors << QStringLiteral("Camera intrinsics are unavailable");
    result.rgb = QVector<float>(rgb.cbegin(), rgb.cend());
    return result;
  }

  std::vector<clc::Vec3d> points;
  points.reserve(point_count);
  for (std::size_t i = 0; i < point_count; ++i) {
    if (i % point_chunk == 0 && cancelled.load()) return {};
    points.push_back({request.positions[i * 3], request.positions[i * 3 + 1], request.positions[i * 3 + 2]});
  }

  std::vector<clc::PreparedProjectionImage> batch;
  const auto add_image = [&](const Source& source, const cv::Mat& image) {
    batch.emplace_back(camera, image, source.camera_from_cloud);
    result.frustum_images.push_back({source.dataset->id, source.cloud_from_lidar,
                                     QSize(image.cols, image.rows)});
  };
  const auto project_batch = [&] {
    if (batch.empty()) return;
    for (std::size_t first = 0; first < points.size() && !cancelled.load(); first += point_chunk) {
      clc::projectRankedCameraRgb(points, first, std::min(first + point_chunk, points.size()), batch, rgb, result.assigned);
    }
    batch.clear();
  };

  if (reuse) {
    for (std::size_t i = 0; i < sources.size(); ++i) {
      if (cancelled.load()) return {};
      add_image(sources[i], images[i]);
    }
    project_batch();
  } else {
    // Keep a decoded cache only when the group fits in one batch. Otherwise each
    // batch releases its images before the next batch is decoded.
    std::vector<cv::Mat> cache_candidates;
    bool cacheable = true;
    std::size_t batch_bytes = 0;
    const auto flush = [&] {
      cacheable = false;
      cache_candidates.clear();
      project_batch();
      batch_bytes = 0;
    };
    for (std::size_t i = 0; i < sources.size(); ++i) {
      if (cancelled.load()) return {};
      const auto& file = requested_files[i];
      cv::Mat image;
      std::uint64_t expected_bytes = 0;
      {
        QFile input(file.path);
        QByteArray encoded;
        // OpenCV takes an int-sized encoded buffer. Read only the size captured
        // by the request, even if the file grows after it is opened.
        if (file.size > 0 && file.size <= std::numeric_limits<int>::max() &&
            input.open(QIODevice::ReadOnly) && input.size() == file.size) {
          encoded = input.read(file.size);
          if (encoded.size() != file.size || !input.read(1).isEmpty() ||
              input.error() != QFileDevice::NoError || input.size() != file.size) {
            encoded.clear();
          }
        }
        const QSize dimensions = projectionImageSize(encoded);
        if (!dimensions.isEmpty()) {
          expected_bytes = static_cast<std::uint64_t>(dimensions.width()) * dimensions.height() * 3;
        }
        // Unrecognized layouts and oversize images are decoded on their own.
        if (!batch.empty() && (!expected_bytes || expected_bytes > image_budget - batch_bytes)) flush();
        if (cancelled.load()) return {};
        if (!encoded.isEmpty()) {
          try {
            const cv::Mat bytes(1, static_cast<int>(encoded.size()), CV_8U, const_cast<char*>(encoded.constData()));
            image = cv::imdecode(bytes, cv::IMREAD_COLOR);
          } catch (const cv::Exception&) {
            // A bad image must not prevent other datasets from contributing.
          }
        }
      }
      if (image.empty()) {
        result.errors << QStringLiteral("%1: cannot read image %2")
                             .arg(QString::fromStdString(sources[i].dataset->id), file.path);
        continue;
      }
      const std::size_t bytes = image.step[0] * image.rows;
      if (bytes > image_budget - batch_bytes) flush();
      if (cancelled.load()) return {};
      add_image(sources[i], image);
      batch_bytes += bytes;
      if (cacheable) cache_candidates.push_back(image);
      if (bytes > image_budget) flush();
    }
    project_batch();
    if (cacheable && !cancelled.load() && cache_candidates.size() == sources.size()) {
      files = std::move(requested_files);
      images = std::move(cache_candidates);
    }
  }

  if (!cancelled.load()) result.rgb = QVector<float>(rgb.cbegin(), rgb.cend());
  return result;
}

// --- AppController (QML-facing session, fusion, calibration, viewer) ---

AppController::AppController(QObject *parent) : QObject(parent) {
  clc::apply_default_fusion_params(session_.fusion_params);
  clc::apply_default_scan_time_params(session_.scan_time);
  clc::apply_default_calibration_params(session_.calibration_params);
  session_.fusion_params.scan_time = session_.scan_time;
  viewer_colormap_debounce_.setSingleShot(true);
  viewer_colormap_debounce_.setInterval(50);
  connect(&viewer_colormap_debounce_, &QTimer::timeout, this,
          &AppController::onViewerColormapDebounce);
  range_colormap_debounce_.setSingleShot(true);
  range_colormap_debounce_.setInterval(50);
  connect(&range_colormap_debounce_, &QTimer::timeout, this,
          &AppController::onRangeColormapDebounce);
  linked_projection_debounce_.setSingleShot(true);
  linked_projection_debounce_.setInterval(50);
  connect(&linked_projection_debounce_, &QTimer::timeout, this,
          &AppController::startLinkedProjection);
  connect(&linked_image_watcher_, &QFileSystemWatcher::fileChanged, this, [this](const QString& path) {
    if (usesLinkedProjection()) refreshLinkedImageFiles(path);
  });
  connect(&linked_image_watcher_, &QFileSystemWatcher::directoryChanged, this, [this] {
    if (!usesLinkedProjection() || !refreshLinkedImageFiles()) updateLinkedImageWatches();
  });
  // Some file systems drop watch notifications when an image is replaced.
  linked_image_poll_.setInterval(500);
  connect(&linked_image_poll_, &QTimer::timeout, this, [this] {
    if (usesLinkedProjection()) refreshLinkedImageFiles();
  });
  connect(this, &AppController::correspondencesChanged, this,
          &AppController::syncCorrespondenceMarkers);
}

AppController::~AppController() {
  linked_projection_cancelled_ = true;
  if (linked_projection_worker_.joinable()) linked_projection_worker_.join();
  worker_cancel_requested_ = true;
  joinWorker();
}

/// Wait for the background worker thread to finish.
void AppController::joinWorker() {
  if (worker_ && worker_->joinable()) {
    worker_->join();
  }
  worker_.reset();
}

/// Update busy flag and gizmo interaction state.
void AppController::setWorkerRunning(bool running) {
  const bool was = worker_running_.exchange(running);
  if (!running) automatic_alignment_running_=false;
  if (was != running) {
    emit busyWorkingChanged();
    emit calibrationDatasetsChanged();
    emit activeDatasetSelectionLockChanged();
    refreshViewerAnnotationState();
  }
  if (!running) {
    worker_cancel_requested_ = false;
  }
}

/// Request cancellation of the active fusion or alignment job.
void AppController::cancelWorker() {
  if (!worker_running_.load()) {
    return;
  }
  worker_cancel_requested_ = true;
  setStatus(QStringLiteral("Cancelling..."));
}

/// AppController::scanDuration implementation.
double AppController::scanDuration() const {
  return activeDatasetEntry().scan_time.scan_duration.value_or(0.0);
}

int AppController::timeOrigin() const {
  return static_cast<int>(activeDatasetEntry().scan_time.time_origin);
}

int AppController::timeUnit() const {
  return static_cast<int>(activeDatasetEntry().scan_time.time_unit);
}

void AppController::setScanDuration(double seconds) {
  if (worker_running_) return;
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty()) && scanDuration() == seconds) return;
  if (main_work_tab_ != 3 && session_.calibration_datasets.empty()) {
    session_.scan_time.scan_duration = seconds;
    session_.fusion_params.scan_time = session_.scan_time;
  } else {
    auto &ds = activeDatasetEntry();
    ds.scan_time.scan_duration = seconds;
    ds.fusion_params.scan_time = ds.scan_time;
  }
  updateRecordingSettings();
  emit scanTimeChanged();
}

void AppController::setTimeOrigin(int origin) {
  if (worker_running_) return;
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty()) && timeOrigin() == origin) return;
  auto value = static_cast<glim_cloud_fusion::TimeOrigin>(origin);
  if (main_work_tab_ != 3 && session_.calibration_datasets.empty()) {
    session_.scan_time.time_origin = value;
    session_.fusion_params.scan_time = session_.scan_time;
  } else {
    auto &ds = activeDatasetEntry();
    ds.scan_time.time_origin = value;
    ds.fusion_params.scan_time = ds.scan_time;
  }
  updateRecordingSettings();
  emit scanTimeChanged();
}

void AppController::setTimeUnit(int unit) {
  if (worker_running_) return;
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty()) && timeUnit() == unit) return;
  auto value = static_cast<glim_cloud_fusion::TimeUnit>(unit);
  if (main_work_tab_ != 3 && session_.calibration_datasets.empty()) {
    session_.scan_time.time_unit = value;
    session_.fusion_params.scan_time = session_.scan_time;
  } else {
    auto &ds = activeDatasetEntry();
    ds.scan_time.time_unit = value;
    ds.fusion_params.scan_time = ds.scan_time;
  }
  updateRecordingSettings();
  emit scanTimeChanged();
}

/// Update Status (QML property backing).
void AppController::setStatus(const QString &message) {
  status_message_ = message;
  emit statusMessageChanged();
}

/// Update Point Count (QML property backing).
void AppController::setPointCount(int count) {
  point_count_ = count;
  emit pointCountChanged();
}

/// Create or validate Active Calibration Dataset before continuing.
void AppController::ensureActiveCalibrationDataset() {
  if (session_.calibration_datasets.empty()) {
    session_.calibration_datasets.emplace_back();
    active_calibration_dataset_index_ = 0;
    emit calibrationDatasetsChanged();
  }
}

clc::DatasetEntry &AppController::activeDatasetEntry() {
  if (main_work_tab_ == 3) {
    session_.ensurePrimaryInspection();
    return session_.inspection_datasets[static_cast<std::size_t>(std::clamp(active_inspection_dataset_index_, 0, static_cast<int>(session_.inspection_datasets.size()) - 1))];
  }
  if (session_.calibration_datasets.empty()) {
    return empty_calibration_dataset_scratch_;
  }
  if (active_calibration_dataset_index_ < 0 ||
      active_calibration_dataset_index_ >=
          static_cast<int>(session_.calibration_datasets.size())) {
    active_calibration_dataset_index_ = 0;
  }
  return session_.calibration_datasets[static_cast<std::size_t>(
      active_calibration_dataset_index_)];
}

const clc::DatasetEntry &AppController::activeDatasetEntry() const {
  if (main_work_tab_ == 3) {
    if (session_.inspection_datasets.empty()) {
      static const clc::DatasetEntry kEmpty;
      return kEmpty;
    }
    return session_.inspection_datasets[static_cast<std::size_t>(std::clamp(active_inspection_dataset_index_, 0, static_cast<int>(session_.inspection_datasets.size()) - 1))];
  }
  if (session_.calibration_datasets.empty()) {
    static const clc::DatasetEntry kEmpty;
    return kEmpty;
  }
  const int idx =
      std::clamp(active_calibration_dataset_index_, 0,
                 static_cast<int>(session_.calibration_datasets.size()) - 1);
  return session_.calibration_datasets[static_cast<std::size_t>(idx)];
}

/// AppController::pcdFileCount implementation.
int AppController::pcdFileCount() const {
  return static_cast<int>(activeDatasetEntry().pcd_paths.size());
}

/// AppController::fusionVoxelResolution implementation.
double AppController::fusionVoxelResolution() const {
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    return activeDatasetEntry().fusion_params.voxel_resolution;
  }
  return session_.fusion_params.voxel_resolution;
}

/// AppController::fusionNumThreads implementation.
int AppController::fusionNumThreads() const {
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    return activeDatasetEntry().fusion_params.num_threads;
  }
  return session_.fusion_params.num_threads;
}

/// AppController::fusionMaxCorrespondence implementation.
double AppController::fusionMaxCorrespondence() const {
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    return activeDatasetEntry().fusion_params.max_correspondence_distance;
  }
  return session_.fusion_params.max_correspondence_distance;
}

/// AppController::fusionKNeighbors implementation.
int AppController::fusionKNeighbors() const {
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    return activeDatasetEntry().fusion_params.k_neighbors;
  }
  return session_.fusion_params.k_neighbors;
}

/// AppController::fusionBackend implementation.
int AppController::fusionBackend() const {
  const auto backend =
      ((main_work_tab_ == 3 || !session_.calibration_datasets.empty()))
          ? activeDatasetEntry().fusion_params.backend
          : session_.fusion_params.backend;
  return backend == glim_cloud_fusion::FusionBackend::GlimSlam ? 1 : 0;
}

/// AppController::fusionBackendIsIntegrator implementation.
bool AppController::fusionBackendIsIntegrator() const {
  return fusionBackend() == 0;
}

/// AppController::fusionTargetNumPoints implementation.
int AppController::fusionTargetNumPoints() const {
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    return activeDatasetEntry().fusion_params.target_num_points;
  }
  return session_.fusion_params.target_num_points;
}

/// AppController::fusionMinDistance implementation.
double AppController::fusionMinDistance() const {
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    return activeDatasetEntry().fusion_params.min_distance;
  }
  return session_.fusion_params.min_distance;
}

/// AppController::fusionIntegratorIvoxResolution implementation.
double AppController::fusionIntegratorIvoxResolution() const {
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    return activeDatasetEntry().fusion_params.integrator_ivox_resolution;
  }
  return session_.fusion_params.integrator_ivox_resolution;
}

/// AppController::fusionIntegratorIvoxMinPointsDist implementation.
double AppController::fusionIntegratorIvoxMinPointsDist() const {
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    return activeDatasetEntry().fusion_params.integrator_ivox_min_points_dist;
  }
  return session_.fusion_params.integrator_ivox_min_points_dist;
}

/// AppController::fusionIvoxResolution implementation.
double AppController::fusionIvoxResolution() const {
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    return activeDatasetEntry().fusion_params.ivox_resolution;
  }
  return session_.fusion_params.ivox_resolution;
}

/// AppController::fusionLmMaxIterations implementation.
int AppController::fusionLmMaxIterations() const {
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    return activeDatasetEntry().fusion_params.lm_max_iterations;
  }
  return session_.fusion_params.lm_max_iterations;
}

/// AppController::correspondenceCount implementation.
int AppController::correspondenceCount() const {
  if (main_work_tab_ == 3 || session_.calibration_datasets.empty()) {
    return 0;
  }
  int total = 0;
  for (const auto &ds : session_.calibration_datasets) {
    total += static_cast<int>(ds.correspondences.size());
  }
  return total;
}

/// AppController::imagePath implementation.
QString AppController::imagePath() const {
  return QString::fromStdString(activeDatasetEntry().image_path);
}

/// AppController::pcdDirectory implementation.
QString AppController::pcdDirectory() const {
  return QString::fromStdString(activeDatasetEntry().cloud_directory);
}

/// AppController::intrinsicsPath implementation.
QString AppController::intrinsicsPath() const {
  return QString::fromStdString(session_.intrinsics_path);
}

/// Update Session Directory (QML property backing).
void AppController::setSessionDirectory(const QString &directory) {
  if (worker_running_) return;
  const QString normalized = normalizedDirectoryPath(directory);
  if (session_directory_ == normalized) {
    return;
  }
  session_directory_ = normalized;
  emit sessionPathsChanged();
}

/// Update Image Path (QML property backing).
void AppController::setImagePath(const QString &path) {
  if (worker_running_) return;
  const QString normalized = QFileInfo(path).absoluteFilePath();
  if (imagePath() == normalized) {
    return;
  }
  if (!validateImageDimensions(normalized, true)) return;
  if (main_work_tab_ == 3) {
    session_.ensurePrimaryInspection();
  } else {
    ensureActiveCalibrationDataset();
  }
  auto &dataset = activeDatasetEntry();
  clc::DatasetEntry with_image = dataset;
  with_image.image_path = normalized.toStdString();
  std::string image_time_err;
  if (!clc::validate_dataset_image_first_scan_time(with_image, image_time_err)) {
    setStatus(QString::fromStdString(image_time_err));
    return;
  }
  dataset.image_path = normalized.toStdString();
  if (!dataset.pcd_paths.empty()) {
    dataset.geometry_error = false;
    fusion_blocked_ = false;
  }
  if (main_work_tab_ == 3) {
    dataset.fused_cloud_path.clear();
    dataset.fusion_complete = false;
    clc::sync_dataset_fusion_status(dataset);
    clearFusedCloudCache();
  }
  qCInfo(lcClcDataset).noquote()
      << QStringLiteral("active dataset image set: %1").arg(normalized);
  invalidateProjectionImageCache();
  refreshCameraPreview();
  if (main_work_tab_ == 3) {
    loadActiveDatasetCloudToViewer();
  } else if (!viewer_positions_.isEmpty()) {
    if (usesLinkedProjection()) {
      std::string error;
      viewer_recording_pose_valid_ = recordingDatasetPose(dataset, viewer_world_from_lidar_, error);
      if (!viewer_recording_pose_valid_) viewer_world_from_lidar_ = clc::Mat4d::identity();
      applySessionToViewer();
    }
    reprojectViewerCameraRgb();
  }
  emit sessionPathsChanged();
}

/// Update Pcd Directory (QML property backing).
void AppController::setPcdDirectory(const QString &path) {
  if (worker_running_) return;
  const QString normalized = normalizedPcdPath(path);
  if (pcdDirectory() == normalized) {
    return;
  }
  if (main_work_tab_ == 3) {
    session_.ensurePrimaryInspection();
  } else {
    ensureActiveCalibrationDataset();
  }
  activeDatasetEntry().cloud_directory = normalized.toStdString();
  qCInfo(lcClcDataset).noquote()
      << QStringLiteral("active dataset lidar catalog path set: %1")
             .arg(normalized);
  refreshPcdCatalog();
  if (main_work_tab_ == 3) {
    loadActiveDatasetCloudToViewer();
  }
  emit sessionPathsChanged();
}

/// Update Inspection Mode (QML property backing).
void AppController::setInspectionMode(bool inspection) {
  setMainWorkTab(inspection ? 3 : 0);
}

/// Update Main Work Tab (QML property backing).
void AppController::setMainWorkTab(int tab) {
  const int clamped = std::clamp(tab, 0, 3);
  if (main_work_tab_ == clamped) {
    return;
  }
  const int previous_tab = main_work_tab_;
  if (previous_tab == 3 && fused_cloud_is_inspection_ && fused_cloud_dataset_index_ && !fused_cloud_.points.empty())
    inspection_fused_cloud_memory_cache_[*fused_cloud_dataset_index_] = fused_cloud_;
  main_work_tab_ = clamped;
  if (previous_tab == 1 && clamped != 1) {
    pending_correspondence_3d_.reset();
    pending_correspondence_2d_.reset();
  }
  selected_correspondence_row_ = -1;
  emit mainWorkTabChanged();
  emit inspectionModeChanged();
  emit correspondencesChanged();
  emit sessionPathsChanged();
  emit scanTimeChanged();
  emit fusionParamsChanged();
  emit pcdCatalogChanged();
  if (main_work_tab_ != 3) {
    if (previous_tab != 3 && usesLinkedProjection() && fusedCloudBelongsToActiveContext()) {
      refreshLinkedImageFiles();
    } else {
      refreshActiveDatasetVisuals();
    }
  } else {
    clearFusedCloudCache();
    clearViewerPointCloud();
    refreshActiveDatasetVisuals();
    refreshRangeImage();
  }
  refreshViewerAnnotationState();
  syncCorrespondenceMarkers();
}

/// Update Active Calibration Dataset Index (QML property backing).
void AppController::setActiveCalibrationDatasetIndex(int index) {
  if (!canChangeActiveCalibrationDataset()) {
    return;
  }
  if (session_.calibration_datasets.empty()) {
    return;
  }
  const int clamped = std::clamp(
      index, 0, static_cast<int>(session_.calibration_datasets.size()) - 1);
  if (active_calibration_dataset_index_ == clamped) {
    return;
  }
  const auto& previous = session_.calibration_datasets[static_cast<std::size_t>(active_calibration_dataset_index_)];
  const auto& next = session_.calibration_datasets[static_cast<std::size_t>(clamped)];
  const bool same_recording = !previous.recording_id.empty() && previous.recording_id == next.recording_id &&
                              viewer_recording_id_ == next.recording_id && !viewer_positions_.isEmpty();
  active_calibration_dataset_index_ = clamped;
  pending_correspondence_3d_.reset();
  pending_correspondence_2d_.reset();
  selected_correspondence_row_ = -1;
  // Fused vs preview intensities use different scales; recompute colormap limits per dataset.
  if (!same_recording) viewer_scalar_bounds_valid_ = false;
  syncActiveDatasetFusionToSession();
  emit calibrationDatasetsChanged();
  emit sessionPathsChanged();
  emit scanTimeChanged();
  emit fusionParamsChanged();
  emit pcdCatalogChanged();
  if (same_recording) {
    clc::Mat4d pose;
    std::string error;
    viewer_recording_pose_valid_ = recordingDatasetPose(next, pose, error);
    viewer_world_from_lidar_ = viewer_recording_pose_valid_ ? pose : clc::Mat4d::identity();
    fused_cloud_dataset_index_ = clamped;
    invalidateProjectionImageCache();
    refreshCameraPreview();
    applySessionToViewer();
    if (!viewer_recording_pose_valid_) {
      setStatus(QStringLiteral("%1: %2").arg(QString::fromStdString(next.id), QString::fromStdString(error)));
    }
  } else {
    refreshActiveDatasetVisuals();
  }
  if (!same_recording && !mask_editor_open_) {
    refreshRangeImage();
  }
  refreshViewerAnnotationState();
  syncCorrespondenceMarkers();
  emit imageMaskChanged();
  emit correspondencesChanged();
}

/// AppController::canChangeActiveCalibrationDataset implementation.
bool AppController::canChangeActiveCalibrationDataset() const {
  return !worker_running_ && !mask_editor_open_ && !image_mask_editor_open_;
}

/// AppController::calibrationDatasetIds implementation.
QStringList AppController::calibrationDatasetIds() const {
  QStringList ids;
  for (const auto &ds : session_.calibration_datasets) {
    ids.append(QString::fromStdString(
        ds.id.empty() ? QStringLiteral("(unnamed)").toStdString() : ds.id));
  }
  return ids;
}

QStringList AppController::inspectionDatasetIds() const {
  QStringList ids;
  for (const auto &ds : session_.inspection_datasets)
    ids.append(ds.id.empty() ? QStringLiteral("(unnamed)") : QString::fromStdString(ds.id));
  return ids;
}

bool AppController::isInspectionDatasetReady(int index) const {
  if (index < 0 || index >= static_cast<int>(session_.inspection_datasets.size())) return false;
  const auto &ds = session_.inspection_datasets[static_cast<std::size_t>(index)];
  if (clc::dataset_ready(ds)) return true;
  const auto it = inspection_fused_cloud_memory_cache_.find(index);
  return !ds.image_path.empty() && !ds.cloud_directory.empty() && !ds.geometry_error &&
         it != inspection_fused_cloud_memory_cache_.end() && !it->second.points.empty();
}

QString AppController::inspectionDatasetTooltip(int index) const {
  if (index < 0 || index >= static_cast<int>(session_.inspection_datasets.size())) return QStringLiteral("Unknown dataset");
  if (isInspectionDatasetReady(index)) return QStringLiteral("Ready for inspection");
  QStringList reasons;
  for (const auto &reason : clc::dataset_not_ready_reasons(session_.inspection_datasets[static_cast<std::size_t>(index)]))
    reasons.append(QString::fromStdString(reason));
  return reasons.isEmpty() ? QStringLiteral("Not ready for inspection") : reasons.join(QStringLiteral("; "));
}

void AppController::setActiveInspectionDatasetIndex(int index) {
  if (!canChangeActiveCalibrationDataset() || index < 0 || index >= static_cast<int>(session_.inspection_datasets.size())) return;
  if (main_work_tab_ == 3 && fused_cloud_is_inspection_ && fused_cloud_dataset_index_ && !fused_cloud_.points.empty())
    inspection_fused_cloud_memory_cache_[*fused_cloud_dataset_index_] = fused_cloud_;
  active_inspection_dataset_index_ = index;
  if (main_work_tab_ != 3) {
    setMainWorkTab(3);
  } else {
    clearFusedCloudCache();
    refreshActiveDatasetVisuals();
    refreshRangeImage();
    emit sessionPathsChanged();
    emit scanTimeChanged();
    emit fusionParamsChanged();
    emit pcdCatalogChanged();
  }
  emit calibrationDatasetsChanged();
}

bool AppController::addInspectionDatasetFromPaths(const QString &image, const QString &lidar, const QString &intrinsics) {
  if (image.isEmpty() || lidar.isEmpty()) { setStatus(QStringLiteral("Image and LiDAR paths are required")); return false; }
  if (!validateImageDimensions(image)) return false;
  const auto scan = clc::scan_pcd_source(normalizedPcdPath(lidar).toStdString(), 0, 0);
  if (!scan.error.empty()) { setStatus(QString::fromStdString(scan.error)); return false; }
  clc::DatasetEntry entry;
  entry.id = clc::dataset_id_from_first_scan(scan.paths);
  if (std::any_of(session_.inspection_datasets.begin(), session_.inspection_datasets.end(),
                  [&](const clc::DatasetEntry &ds) { return !entry.id.empty() && ds.id == entry.id; })) {
    setStatus(QStringLiteral("Inspection dataset '%1' already exists").arg(QString::fromStdString(entry.id)));
    return false;
  }
  entry.image_path = QFileInfo(image).absoluteFilePath().toStdString();
  entry.cloud_directory = normalizedPcdPath(lidar).toStdString();
  entry.pcd_paths = scan.paths;
  entry.fusion_params = session_.fusion_params;
  entry.scan_time = session_.scan_time;
  entry.fusion_params.scan_time = entry.scan_time;
  std::string err;
  if (!clc::validate_dataset_image_first_scan_time(entry, err)) { setStatus(QString::fromStdString(err)); return false; }
  if (!ensureDatasetIntrinsics(intrinsics)) return false;
  clc::sync_dataset_fusion_status(entry);
  session_.inspection_datasets.push_back(std::move(entry));
  setActiveInspectionDatasetIndex(static_cast<int>(session_.inspection_datasets.size()) - 1);
  emit calibrationDatasetsChanged();
  setStatus(QStringLiteral("Inspection dataset added"));
  return true;
}

void AppController::removeActiveInspectionDataset() {
  if (!canChangeActiveCalibrationDataset() || session_.inspection_datasets.empty()) return;
  const int removed = active_inspection_dataset_index_;
  session_.inspection_datasets.erase(session_.inspection_datasets.begin() + removed);
  std::unordered_map<int, glim_cloud_fusion::DensePointCloud> shifted;
  for (auto &entry : inspection_fused_cloud_memory_cache_) {
    if (entry.first != removed) shifted.emplace(entry.first > removed ? entry.first - 1 : entry.first, std::move(entry.second));
  }
  inspection_fused_cloud_memory_cache_ = std::move(shifted);
  clearFusedCloudCache();
  active_inspection_dataset_index_ = std::max(0, std::min(active_inspection_dataset_index_, static_cast<int>(session_.inspection_datasets.size()) - 1));
  if (session_.inspection_datasets.empty()) setMainWorkTab(0);
  else setActiveInspectionDatasetIndex(active_inspection_dataset_index_);
  emit calibrationDatasetsChanged();
}

/// AppController::activeDatasetReady implementation.
bool AppController::activeDatasetReady() const {
  return isCalibrationDatasetReady(active_calibration_dataset_index_);
}

/// AppController::canPickCorrespondences implementation.
bool AppController::canPickCorrespondences() const {
  if (session_.camera.intrinsics.size() != 4 || session_.calibration_datasets.empty() ||
      active_calibration_dataset_index_ < 0 ||
      active_calibration_dataset_index_ >=
          static_cast<int>(session_.calibration_datasets.size())) {
    return false;
  }
  const auto& dataset = session_.calibration_datasets[static_cast<std::size_t>(active_calibration_dataset_index_)];
  if (usesLinkedProjection() && !viewer_recording_pose_valid_) return false;
  if (!dataset.recording_id.empty() && !calibrationDatasetHasUsableCloud(active_calibration_dataset_index_)) return false;
  return clc::dataset_pickable(dataset);
}

/// AppController::isCalibrationDatasetReady implementation.
bool AppController::inMemoryFusedCloudForDataset(int dataset_index) const {
  if (dataset_index < 0) {
    return false;
  }
  const auto cached =
      calibration_fused_cloud_memory_cache_.find(dataset_index);
  if (cached != calibration_fused_cloud_memory_cache_.end() &&
      !cached->second.points.empty()) {
    return true;
  }
  if (!fused_cloud_dataset_index_.has_value() ||
      *fused_cloud_dataset_index_ != dataset_index || fused_cloud_is_inspection_) {
    return false;
  }
  return !fused_cloud_.points.empty();
}

bool AppController::calibrationDatasetBaseFieldsOk(
    const clc::DatasetEntry& dataset) const {
  return !dataset.image_path.empty() && !dataset.cloud_directory.empty() &&
         !dataset.geometry_error;
}

bool AppController::calibrationDatasetHasUsableCloud(int dataset_index) const {
  if (dataset_index < 0 ||
      dataset_index >= static_cast<int>(session_.calibration_datasets.size())) {
    return false;
  }
  const auto& ds =
      session_.calibration_datasets[static_cast<std::size_t>(dataset_index)];
  if (!calibrationDatasetBaseFieldsOk(ds)) {
    return false;
  }
  if (!ds.recording_id.empty()) {
    const auto* recording = recordingForDataset(ds);
    if (!recording || !recording->fusion_complete ||
        recording->scan_poses.size() != recording->pcd_paths.size()) return false;
    const auto cached = recording_cloud_cache_.find(recording->id);
    return (cached != recording_cloud_cache_.end() && cached->second && !cached->second->points.empty()) ||
           (!recording->fused_cloud_path.empty() && std::filesystem::exists(recording->fused_cloud_path));
  }
  if (clc::dataset_is_single_scan(ds)) {
    return ds.fusion_complete && !ds.pcd_paths.empty();
  }
  if (clc::dataset_fused_cloud_file_present(ds)) {
    return true;
  }
  return inMemoryFusedCloudForDataset(dataset_index);
}

bool AppController::isCalibrationDatasetReady(int index) const {
  return calibrationDatasetHasUsableCloud(index);
}

void AppController::onFusedCloudDiskLoadFailed(clc::DatasetEntry& dataset,
                                               const QString& path) {
  dataset.fusion_complete = false;
  clc::sync_dataset_fusion_status(dataset);
  if (fused_cloud_dataset_index_.has_value()) {
    clearFusedCloudCache();
  }
  emit calibrationDatasetsChanged();
  setStatus(QStringLiteral("Fused cloud missing or unreadable: %1").arg(path));
  qCWarning(lcClcDataset).noquote()
      << QStringLiteral("fused cloud load failed: %1").arg(path);
}

/// AppController::calibrationDatasetTooltip implementation.
QString AppController::calibrationDatasetTooltip(int index) const {
  if (index < 0 ||
      index >= static_cast<int>(session_.calibration_datasets.size())) {
    return QStringLiteral("Unknown dataset");
  }
  if (isCalibrationDatasetReady(index)) {
    return QStringLiteral("Ready for initial alignment and calibration");
  }
  const auto& ds =
      session_.calibration_datasets[static_cast<std::size_t>(index)];
  auto reasons = clc::dataset_not_ready_reasons(ds);
  if (reasons.empty() && calibrationDatasetBaseFieldsOk(ds) &&
      !calibrationDatasetHasUsableCloud(index)) {
    reasons.push_back(
        "usable point cloud not available (fuse multi-scan or restore fused PCD)");
  }
  if (reasons.empty()) {
    return QStringLiteral("Not ready for calibration");
  }
  QStringList parts;
  for (const auto& reason : reasons) {
    parts.append(QString::fromStdString(reason));
  }
  return QStringLiteral("Not ready: %1").arg(parts.join(QStringLiteral("; ")));
}

/// AppController::manualInitialGuessSupportsMultiDataset implementation.
bool AppController::manualInitialGuessSupportsMultiDataset() const {
  return clc::InitialGuessTraits<
      clc::ManualGuessProvider>::supports_multi_dataset;
}

/// Update Initial Alignment Method (QML property backing).
void AppController::setInitialAlignmentMethod(int method) {
  if (worker_running_) return;
  if (initial_alignment_method_ == method) {
    return;
  }
  initial_alignment_method_ = method;
  emit initialAlignmentMethodChanged();
  emit correspondencesChanged();
}

/// Update Mask Preview Dataset Index (QML property backing).
void AppController::setMaskPreviewDatasetIndex(int index) {
  if (session_.calibration_datasets.empty()) {
    return;
  }
  const int clamped = std::clamp(
      index, 0, static_cast<int>(session_.calibration_datasets.size()) - 1);
  if (mask_preview_dataset_index_ == clamped) {
    return;
  }
  mask_preview_dataset_index_ = clamped;
  mask_preview_scan_index_ = 0;
  emit maskPreviewDatasetIndexChanged();
  if (mask_editor_open_) {
    refreshRangeImage();
  }
}

int AppController::maskPreviewScanCount() const {
  if (main_work_tab_ == 3) {
    if (active_inspection_dataset_index_ < 0 || active_inspection_dataset_index_ >= static_cast<int>(session_.inspection_datasets.size())) return 0;
    return static_cast<int>(session_.inspection_datasets[static_cast<std::size_t>(active_inspection_dataset_index_)].pcd_paths.size());
  }
  if (mask_preview_dataset_index_ < 0 || mask_preview_dataset_index_ >= static_cast<int>(session_.calibration_datasets.size())) return 0;
  return static_cast<int>(session_.calibration_datasets[static_cast<std::size_t>(mask_preview_dataset_index_)].pcd_paths.size());
}

void AppController::setMaskPreviewScanIndex(int index) {
  const int count = maskPreviewScanCount();
  if (count <= 0) return;
  const int clamped = std::clamp(index, 0, count - 1);
  if (mask_preview_scan_index_ == clamped) return;
  mask_preview_scan_index_ = clamped;
  refreshRangeImage();
}

void AppController::rotateMaskPreview() {
  mask_preview_rotation_ = (mask_preview_rotation_ + 90) % 360;
  refreshRangeImage();
}

void AppController::setMaskMinRange(double value) {
  value = std::max(0.0, value);
  if (qFuzzyCompare(session_.global_mask.min_range + 1.0, value + 1.0)) return;
  session_.global_mask.min_range = value;
  invalidateRecordingsForScanMask(maskRasterWidth(), maskRasterHeight());
  setStatus(QStringLiteral("Range filter changed — fuse affected datasets again"));
  rememberActiveScanMask();
  refreshRangeImage();
  emit maskChanged();
}

void AppController::setMaskMaxRange(double value) {
  value = std::max(0.0, value);
  if (qFuzzyCompare(session_.global_mask.max_range + 1.0, value + 1.0)) return;
  session_.global_mask.max_range = value;
  invalidateRecordingsForScanMask(maskRasterWidth(), maskRasterHeight());
  setStatus(QStringLiteral("Range filter changed — fuse affected datasets again"));
  rememberActiveScanMask();
  refreshRangeImage();
  emit maskChanged();
}

/// AppController::setMaskEditorOpen implementation.
void AppController::setMaskEditorOpen(bool open) {
  if (mask_editor_open_ == open) {
    return;
  }
  mask_editor_open_ = open;
  if (open) mask_preview_scan_index_ = 0;
  if (open && main_work_tab_ == 3) {
    refreshRangeImage();
  } else if (open && !session_.calibration_datasets.empty()) {
    mask_preview_dataset_index_ = std::clamp(
        active_calibration_dataset_index_, 0,
        static_cast<int>(session_.calibration_datasets.size()) - 1);
    emit maskPreviewDatasetIndexChanged();
    refreshRangeImage();
  } else if (!open) {
    refreshRangeImage();
  }
  emit maskEditorOpenChanged();
  emit activeDatasetSelectionLockChanged();
}

/// AppController::activeDatasetIsSingleScan implementation.
bool AppController::activeDatasetIsSingleScan() const {
  return clc::dataset_is_single_scan(activeDatasetEntry());
}

/// AppController::addDatasetDefaultImagePath implementation.
QString AppController::addDatasetDefaultImagePath() const {
#ifdef CLC_DEV_ADD_DATASET_DEFAULTS
  return QStringLiteral(
      "/Users/rasmus/Downloads/pbb-muc-255-1-fasssauna-high-freq-approach/"
      "sequence1/2026-10-01T18_42_13_624Z.png");
#else
  return {};
#endif
}

/// AppController::addDatasetDefaultLidarPath implementation.
QString AppController::addDatasetDefaultLidarPath() const {
#ifdef CLC_DEV_ADD_DATASET_DEFAULTS
  return QStringLiteral(
      "/Users/rasmus/Downloads/pbb-muc-255-1-fasssauna-high-freq-approach/"
      "sequence1.pcd");
#else
  return {};
#endif
}

/// AppController::addDatasetDefaultIntrinsicsPath implementation.
QString AppController::addDatasetDefaultIntrinsicsPath() const {
#ifdef CLC_DEV_ADD_DATASET_DEFAULTS
  return QStringLiteral("/Users/rasmus/Documents/Projects/autocrane-core/"
                        "config/pbb/muc/shared/calibration/"
                        "cam_bridge_narrow_rotated_upright.yml");
#else
  return {};
#endif
}

/// AppController::pickAddDatasetImage implementation.
QString AppController::pickAddDatasetImage(const QString &initial_dir) {
  const QString start =
      initial_dir.isEmpty() ? addDatasetDefaultImagePath() : initial_dir;
  return QFileDialog::getOpenFileName(
      nullptr, QStringLiteral("Camera image for new dataset"), start,
      QStringLiteral("Images (*.png *.jpg *.jpeg *.bmp *.tif *.tiff)"));
}

/// AppController::pickAddDatasetLidarFile implementation.
QString AppController::pickAddDatasetLidarFile(const QString &initial_dir) {
  QString start = initial_dir;
  if (start.isEmpty()) {
    start = addDatasetDefaultLidarPath();
  }
  return pickPcdFileDialog(QStringLiteral("LiDAR scan file for new dataset"),
                           start);
}

/// AppController::pickAddDatasetLidarFolder implementation.
QString AppController::pickAddDatasetLidarFolder(const QString &initial_dir) {
  QString start = initial_dir;
  if (start.isEmpty()) {
    start = addDatasetDefaultLidarPath();
  }
  return pickPcdFolderDialog(
      QStringLiteral("LiDAR scan folder for new dataset"), start);
}

/// AppController::pickAddDatasetIntrinsics implementation.
QString AppController::pickAddDatasetIntrinsics(const QString &initial_dir) {
  const QString start =
      initial_dir.isEmpty() ? addDatasetDefaultIntrinsicsPath() : initial_dir;
  return QFileDialog::getOpenFileName(
      nullptr, QStringLiteral("Camera intrinsics for session"), start,
      QStringLiteral("YAML (*.yaml *.yml);;OpenCV (*.xml)"));
}

QString AppController::pickRecordingDirectory(const QString& title, const QString& initial_dir) {
  return QFileDialog::getExistingDirectory(nullptr, title, initial_dir);
}

QStringList AppController::recordingImages(const QString& directory) const {
  QDir dir(directory);
  const auto files = dir.entryInfoList({QStringLiteral("*.png"), QStringLiteral("*.jpg"),
      QStringLiteral("*.jpeg"), QStringLiteral("*.bmp"), QStringLiteral("*.tif"),
      QStringLiteral("*.tiff")}, QDir::Files, QDir::Name);
  QStringList images;
  for (const auto& file : files) images.push_back(file.absoluteFilePath());
  return images;
}

QVariantMap AppController::matchRecordingImage(const QString& image, const QString& scans,
                                                const QString& recording_id, bool interpolate) const {
  auto paths = clc::list_pcd_files(scans.toStdString());
  if (!recording_id.isEmpty()) {
    const auto recording = std::find_if(session_.recordings.begin(), session_.recordings.end(),
        [&](const auto& entry) { return entry.id == recording_id.toStdString(); });
    if (recording == session_.recordings.end()) return {{QStringLiteral("valid"), false}, {QStringLiteral("error"), QStringLiteral("Recording no longer exists")}};
    paths = recording->pcd_paths;
  }
  std::string error;
  clc::ScanAssociation match;
  if (!clc::finalize_pcd_catalog_paths(paths, error) ||
      !clc::associate_image_with_scans(image.toStdString(), paths,
          interpolate ? clc::PoseAssociationMode::Interpolate : clc::PoseAssociationMode::ClosestScan,
          match, error)) {
    return {{QStringLiteral("valid"), false}, {QStringLiteral("error"), QString::fromStdString(error)}};
  }
  const auto preview = std::abs(match.image_stamp - match.before_stamp) <=
                       std::abs(match.after_stamp - match.image_stamp) ? match.before : match.after;
  return {{QStringLiteral("valid"), true},
          {QStringLiteral("before"), QString::fromStdString(paths[match.before])},
          {QStringLiteral("after"), QString::fromStdString(paths[match.after])},
          {QStringLiteral("beforeDelta"), match.before_stamp - match.image_stamp},
          {QStringLiteral("afterDelta"), match.after_stamp - match.image_stamp},
          {QStringLiteral("preview"), QString::fromStdString(paths[preview])}};
}

bool AppController::previewRecordingScan(QObject* viewer, const QString& path) {
  auto* item = qobject_cast<psiviz::PointCloudItem*>(viewer);
  if (item && path.isEmpty()) return true;
  clc::PointXYZITCloud cloud;
  std::string error;
  if (!item || !clc::load_pcd_xyzit(path.toStdString(), cloud, error, true)) {
    if (!error.empty()) setStatus(QString::fromStdString(error));
    return false;
  }
  QVector<float> positions;
  QVector<float> intensities;
  positions.reserve(static_cast<qsizetype>(cloud.scan.points.size() * 3));
  intensities.reserve(static_cast<qsizetype>(cloud.scan.points.size()));
  for (std::size_t i = 0; i < cloud.scan.points.size(); ++i) {
    const auto& point = cloud.scan.points[i];
    positions << point.x() << point.y() << point.z();
    intensities << (i < cloud.scan.intensities.size() ? cloud.scan.intensities[i] : 0.0f);
  }
  const bool first_cloud = !item->hasPointCloudContent();
  item->setPointCloudData(positions, intensities, {});
  if (first_cloud) item->frameCameraToContent();
  return true;
}

bool AppController::calibrationDatasetLinked(int index) const {
  return index >= 0 && index < static_cast<int>(session_.calibration_datasets.size()) &&
         !session_.calibration_datasets[index].recording_id.empty();
}

bool AppController::calibrationDatasetsLinked(int first, int second) const {
  return calibrationDatasetLinked(first) && calibrationDatasetLinked(second) &&
         session_.calibration_datasets[first].recording_id == session_.calibration_datasets[second].recording_id;
}

QVariantMap AppController::activeRecording() const {
  if (main_work_tab_ == 3 || session_.calibration_datasets.empty()) return {};
  const auto* recording = recordingForDataset(activeDatasetEntry());
  if (!recording) return {};
  QVariantList selections;
  for (const auto& dataset : session_.calibration_datasets) {
    if (dataset.recording_id == recording->id) {
      selections.push_back(QVariantMap{{QStringLiteral("image"), QString::fromStdString(dataset.image_path)},
                                       {QStringLiteral("interpolate"), dataset.interpolate_pose}});
    }
  }
  return {{QStringLiteral("id"), QString::fromStdString(recording->id)},
          {QStringLiteral("images"), QString::fromStdString(recording->image_directory)},
          {QStringLiteral("scans"), QString::fromStdString(recording->cloud_directory)},
          {QStringLiteral("selections"), selections}};
}

bool AppController::applyRecording(const QString& recording_id, const QString& images,
                                   const QString& scans, const QString& intrinsics,
                                   const QVariantList& selections) {
  if (worker_running_ || selections.empty() || images.isEmpty() || scans.isEmpty()) {
    setStatus(QStringLiteral("Choose recording folders and at least one image"));
    return false;
  }
  const std::string id = recording_id.isEmpty() ? QUuid::createUuid().toString(QUuid::WithoutBraces).toStdString()
                                                 : recording_id.toStdString();
  auto existing = std::find_if(session_.recordings.begin(), session_.recordings.end(),
      [&](const clc::RecordingEntry& value) { return value.id == id; });
  if (!recording_id.isEmpty() && existing == session_.recordings.end()) {
    setStatus(QStringLiteral("Recording no longer exists"));
    return false;
  }
  clc::PcdDirectoryScan scan;
  if (existing == session_.recordings.end()) {
    scan = clc::scan_pcd_source(scans.toStdString(), 0, 0);
  } else {
    scan.paths = existing->pcd_paths;
    for (const auto& path : scan.paths) {
      if (!std::filesystem::exists(path)) {
        scan.error = "recording scan is missing: " + path;
        break;
      }
    }
  }
  if (!scan.error.empty() || scan.paths.empty()) {
    setStatus(QString::fromStdString(scan.error.empty() ? "No scans found" : scan.error));
    return false;
  }
  std::vector<clc::DatasetEntry> selected;
  QSize selected_image_size;
  for (const auto& value : selections) {
    const auto selection = value.toMap();
    const QString image = QFileInfo(selection.value(QStringLiteral("image")).toString()).absoluteFilePath();
    const bool interpolate = selection.value(QStringLiteral("interpolate")).toBool();
    if (!QFileInfo::exists(image) || QFileInfo(image).absolutePath() != QDir(images).absolutePath() ||
        !validateImageDimensions(image) ||
        std::any_of(selected.begin(), selected.end(), [&](const auto& entry) { return entry.image_path == image.toStdString(); })) {
      setStatus(QStringLiteral("Each selected image must exist and be selected once"));
      return false;
    }
    const QSize image_size = QImage(image).size();
    if (selected_image_size.isValid() && image_size != selected_image_size) {
      setStatus(QStringLiteral("Selected images must have matching dimensions"));
      return false;
    }
    selected_image_size = image_size;
    clc::ScanAssociation association;
    std::string error;
    if (!clc::associate_image_with_scans(image.toStdString(), scan.paths,
        interpolate ? clc::PoseAssociationMode::Interpolate : clc::PoseAssociationMode::ClosestScan,
        association, error)) {
      setStatus(QString::fromStdString(error));
      return false;
    }
    clc::DatasetEntry dataset;
    const auto prior = std::find_if(session_.calibration_datasets.begin(), session_.calibration_datasets.end(),
        [&](const auto& value) { return value.recording_id == id && value.image_path == image.toStdString() &&
                                        value.interpolate_pose == interpolate && value.scan_before == association.before &&
                                        value.scan_after == association.after; });
    if (prior != session_.calibration_datasets.end()) dataset = *prior;
    else {
      dataset.id = QFileInfo(image).completeBaseName().toStdString();
      if (!clc::calibration_dataset_id_unique(session_, dataset.id) ||
          std::any_of(selected.begin(), selected.end(), [&](const auto& entry) { return entry.id == dataset.id; })) {
        dataset.id += "-" + QUuid::createUuid().toString(QUuid::WithoutBraces).left(8).toStdString();
      }
    }
    dataset.image_path = image.toStdString();
    dataset.recording_id = id;
    dataset.interpolate_pose = interpolate;
    dataset.scan_before = association.before;
    dataset.scan_after = association.after;
    dataset.cloud_directory = QFileInfo(scans).absoluteFilePath().toStdString();
    dataset.pcd_paths = scan.paths;
    dataset.fusion_params = existing == session_.recordings.end() ? session_.fusion_params : existing->fusion_params;
    dataset.scan_time = dataset.fusion_params.scan_time;
    if (existing != session_.recordings.end()) {
      dataset.fusion_complete = existing->fusion_complete;
      dataset.fused_cloud_path = existing->fused_cloud_path;
    }
    selected.push_back(std::move(dataset));
  }
  if (!ensureDatasetIntrinsics(intrinsics)) return false;
  if (existing == session_.recordings.end()) {
    clc::RecordingEntry recording;
    recording.id = id;
    recording.image_directory = QFileInfo(images).absoluteFilePath().toStdString();
    recording.cloud_directory = QFileInfo(scans).absoluteFilePath().toStdString();
    recording.pcd_paths = scan.paths;
    recording.fusion_params = session_.fusion_params;
    session_.recordings.push_back(std::move(recording));
  }
  const auto previous_datasets = session_.calibration_datasets;
  clc::erase_placeholder_calibration_datasets(session_);
  auto& datasets = session_.calibration_datasets;
  const auto position = std::find_if(datasets.begin(), datasets.end(),
      [&](const auto& dataset) { return dataset.recording_id == id; });
  const std::size_t insert_index = static_cast<std::size_t>(position - datasets.begin());
  datasets.erase(std::remove_if(datasets.begin(), datasets.end(),
      [&](const auto& dataset) { return dataset.recording_id == id; }), datasets.end());
  datasets.insert(datasets.begin() + static_cast<std::ptrdiff_t>(insert_index), selected.begin(), selected.end());
  reindexCalibrationCloudCache(previous_datasets);
  active_calibration_dataset_index_ = static_cast<int>(insert_index);
  clearFusedCloudCache();
  ensureImageMaskStorage();
  if (main_work_tab_ == 3) setMainWorkTab(0);
  emit calibrationDatasetsChanged();
  emit pcdCatalogChanged();
  emit sessionPathsChanged();
  refreshActiveDatasetVisuals();
  emit correspondencesChanged();
  setStatus(QStringLiteral("Recording datasets updated"));
  return true;
}

/// AppController::addCalibrationDatasetFromPaths implementation.
bool AppController::addCalibrationDatasetFromPaths(
    const QString &image_path, const QString &lidar_path,
    const QString &intrinsics_path) {
  if (worker_running_) return false;
  if (!image_path.isEmpty() && !validateImageDimensions(image_path)) return false;
  if (image_path.isEmpty()) {
    setStatus(QStringLiteral("Camera image path is required"));
    return false;
  }
  if (lidar_path.isEmpty()) {
    setStatus(
        QStringLiteral("LiDAR path (directory or .pcd file) is required"));
    return false;
  }

  int ref_w = 0;
  int ref_h = 0;
  const auto scan = clc::scan_pcd_source(lidar_path.toStdString(), 0, 0);
  if (!scan.error.empty()) {
    setStatus(QString::fromStdString(scan.error));
    return false;
  }
  const std::string id = clc::dataset_id_from_first_scan(scan.paths);
  if (!clc::calibration_dataset_id_unique(session_, id)) {
    setStatus(
        QStringLiteral(
            "Dataset id '%1' already exists (duplicate first-scan timestamp)")
            .arg(QString::fromStdString(id)));
    return false;
  }

  clc::DatasetEntry entry;
  entry.id = id;
  entry.image_path = QFileInfo(image_path).absoluteFilePath().toStdString();
  entry.cloud_directory = normalizedPcdPath(lidar_path).toStdString();
  entry.pcd_paths = scan.paths;
  entry.geometry_error = false;
  clc::sync_dataset_fusion_status(entry);
  if (!session_.calibration_datasets.empty()) {
    entry.fusion_params = session_.calibration_datasets.front().fusion_params;
    entry.scan_time = session_.calibration_datasets.front().scan_time;
  } else {
    entry.fusion_params = session_.fusion_params;
    entry.scan_time = session_.scan_time;
    entry.fusion_params.scan_time = entry.scan_time;
  }


  clc::DatasetEntry time_probe;
  time_probe.image_path = QFileInfo(image_path).absoluteFilePath().toStdString();
  time_probe.pcd_paths = scan.paths;
  std::string image_time_err;
  if (!clc::validate_dataset_image_first_scan_time(time_probe, image_time_err)) {
    setStatus(QString::fromStdString(image_time_err));
    return false;
  }
  if (!ensureDatasetIntrinsics(intrinsics_path)) return false;

  session_.calibration_datasets.erase(
      std::remove_if(session_.calibration_datasets.begin(),
                     session_.calibration_datasets.end(),
                     clc::calibration_dataset_is_placeholder),
      session_.calibration_datasets.end());
  session_.calibration_datasets.push_back(entry);
  ensureImageMaskStorage();
  active_calibration_dataset_index_ =
      static_cast<int>(session_.calibration_datasets.size()) - 1;
  if (main_work_tab_ == 3) setMainWorkTab(0);
  fusion_blocked_ = false;
  clearFusedCloudCache();
  emit calibrationDatasetsChanged();
  emit pcdCatalogChanged();
  emit sessionPathsChanged();
  emit imageMaskChanged();
  refreshRangeImage();
  refreshActiveDatasetVisuals();
  setStatus(QStringLiteral("Added calibration dataset %1")
                .arg(QString::fromStdString(id)));
  logDatasetCatalogEntry(active_calibration_dataset_index_,
                         session_.calibration_datasets.back(),
                         QStringLiteral("added"));
  return true;
}

/// AppController::removeActiveCalibrationDataset implementation.
void AppController::removeActiveCalibrationDataset() {
  if (worker_running_) return;
  if (session_.calibration_datasets.empty()) {
    return;
  }
  rememberActiveScanMask();
  logDatasetCatalogEntry(active_calibration_dataset_index_,
                         activeDatasetEntry(), QStringLiteral("removing"));
  const auto recording_id = activeDatasetEntry().recording_id;
  const auto previous_datasets = session_.calibration_datasets;
  if (recording_id.empty()) {
    session_.calibration_datasets.erase(session_.calibration_datasets.begin() +
                                        active_calibration_dataset_index_);
  } else {
    auto& datasets = session_.calibration_datasets;
    datasets.erase(std::remove_if(datasets.begin(), datasets.end(), [&](const auto& dataset) {
      return dataset.recording_id == recording_id;
    }), datasets.end());
    session_.recordings.erase(std::remove_if(session_.recordings.begin(), session_.recordings.end(),
        [&](const auto& recording) { return recording.id == recording_id; }), session_.recordings.end());
    recording_cloud_cache_.erase(recording_id);
  }
  clc::erase_placeholder_calibration_datasets(session_);
  if (session_.calibration_datasets.empty()) {
    image_mask_pixels_by_dataset_.clear();
    image_mask_ops_by_dataset_.clear();
  } else {
    ensureImageMaskStorage();
  }
  if (recording_id.empty()) clearCalibrationFusedCloudMemoryCache();
  else reindexCalibrationCloudCache(previous_datasets);
  clearFusedCloudCache();
  pending_correspondence_3d_.reset();
  pending_correspondence_2d_.reset();
  selected_correspondence_row_ = -1;
  if (session_.calibration_datasets.empty()) {
    active_calibration_dataset_index_ = 0;
    empty_calibration_dataset_scratch_ = {};
    resetSessionStructuredScanState();
    emit calibrationDatasetsChanged();
    emit pcdCatalogChanged();
    emit sessionPathsChanged();
    emit fusionParamsChanged();
    emit scanTimeChanged();
    clearCalibrationDatasetVisuals();
    emit correspondencesChanged();
    setStatus(QStringLiteral("Calibration dataset removed"));
    return;
  }
  active_calibration_dataset_index_ =
      std::min(active_calibration_dataset_index_,
               static_cast<int>(session_.calibration_datasets.size()) - 1);
  mask_preview_dataset_index_ = std::clamp(
      mask_preview_dataset_index_, 0,
      static_cast<int>(session_.calibration_datasets.size()) - 1);
  emit maskPreviewDatasetIndexChanged();
  emit calibrationDatasetsChanged();
  emit pcdCatalogChanged();
  emit sessionPathsChanged();
  emit fusionParamsChanged();
  emit scanTimeChanged();
  syncActiveDatasetFusionToSession();
  refreshActiveDatasetVisuals();
  emit imageMaskChanged();
  emit correspondencesChanged();
}

/// Copy Active Dataset Fusion To Session between session model and UI.
void AppController::syncActiveDatasetFusionToSession() {
  if (main_work_tab_ == 3 || session_.calibration_datasets.empty()) {
    return;
  }
  const auto &ds = activeDatasetEntry();
  session_.fusion_params = ds.fusion_params;
  session_.scan_time = ds.scan_time;
  session_.fusion_params.scan_time = ds.scan_time;
}

void AppController::updateRecordingSettings() {
  if (main_work_tab_ == 3 || session_.calibration_datasets.empty()) return;
  const auto& active = activeDatasetEntry();
  if (active.recording_id.empty()) return;
  const std::string id = active.recording_id;
  const auto params = active.fusion_params;
  const auto scan_time = active.scan_time;
  auto recording = std::find_if(session_.recordings.begin(), session_.recordings.end(),
      [&](const clc::RecordingEntry& value) { return value.id == id; });
  if (recording == session_.recordings.end()) return;
  recording->fusion_params = params;
  recording->fusion_complete = false;
  recording->scan_poses.clear();
  recording->fused_cloud_path.clear();
  recording_cloud_cache_.erase(id);
  for (auto& dataset : session_.calibration_datasets) {
    if (dataset.recording_id == id) {
      dataset.fusion_params = params;
      dataset.scan_time = scan_time;
      dataset.fusion_complete = false;
      dataset.fused_cloud_path.clear();
    }
  }
  clearFusedCloudCache();
  uploadActiveDatasetPreviewScanToViewer();
  emit calibrationDatasetsChanged();
}

void AppController::invalidateRecordingsForScanMask(int width, int height) {
  if (width <= 0 || height <= 0) return;
  bool clear_active = false;
  for (auto& recording : session_.recordings) {
    if (recording.pcd_paths.empty()) continue;
    int scan_width = 0;
    int scan_height = 0;
    std::string error;
    if (!clc::read_pcd_dimensions(recording.pcd_paths.front(), scan_width, scan_height, error) ||
        scan_width != width || scan_height != height) continue;
    recording.fusion_complete = false;
    recording.scan_poses.clear();
    recording.fused_cloud_path.clear();
    recording_cloud_cache_.erase(recording.id);
    if (main_work_tab_ != 3 && !session_.calibration_datasets.empty() &&
        activeDatasetEntry().recording_id == recording.id) clear_active = true;
    for (auto& dataset : session_.calibration_datasets) {
      if (dataset.recording_id == recording.id) {
        dataset.fusion_complete = false;
        dataset.fused_cloud_path.clear();
      }
    }
  }
  const auto invalidate = [&](auto& datasets, auto& cache, bool inspection) {
    for (std::size_t i = 0; i < datasets.size(); ++i) {
      auto& dataset = datasets[i];
      if (!dataset.recording_id.empty() || dataset.pcd_paths.empty()) continue;
      int scan_width = 0, scan_height = 0;
      std::string error;
      if (!clc::read_pcd_dimensions(dataset.pcd_paths.front(), scan_width, scan_height, error) ||
          scan_width != width || scan_height != height) continue;
      dataset.fusion_complete = false;
      dataset.fused_cloud_path.clear();
      cache.erase(static_cast<int>(i));
      if (fused_cloud_dataset_index_ && *fused_cloud_dataset_index_ == static_cast<int>(i) &&
          fused_cloud_is_inspection_ == inspection) clear_active = true;
    }
  };
  invalidate(session_.calibration_datasets, calibration_fused_cloud_memory_cache_, false);
  invalidate(session_.inspection_datasets, inspection_fused_cloud_memory_cache_, true);
  if (clear_active) clearFusedCloudCache();
  emit calibrationDatasetsChanged();
}

/// AppController::correspondenceTable implementation.
QVariantList AppController::correspondenceTable() const {
  QVariantList rows;
  if (main_work_tab_ == 3) {
    return rows;
  }
  int global = 0;
  for (int di = 0; di < static_cast<int>(session_.calibration_datasets.size());
       ++di) {
    const auto &ds =
        session_.calibration_datasets[static_cast<std::size_t>(di)];
    const bool editable = (di == active_calibration_dataset_index_);
    for (int ri = 0; ri < static_cast<int>(ds.correspondences.size()); ++ri) {
      const auto &c = ds.correspondences[static_cast<std::size_t>(ri)];
      QVariantMap row;
      row.insert(QStringLiteral("globalIndex"), global);
      row.insert(QStringLiteral("datasetIndex"), di);
      row.insert(QStringLiteral("rowIndex"), ri);
      row.insert(QStringLiteral("datasetId"), QString::fromStdString(ds.id));
      row.insert(QStringLiteral("u"), c.u);
      row.insert(QStringLiteral("v"), c.v);
      row.insert(QStringLiteral("x"), c.x);
      row.insert(QStringLiteral("y"), c.y);
      row.insert(QStringLiteral("z"), c.z);
      row.insert(QStringLiteral("editable"), editable);
      row.insert(QStringLiteral("selected"),
                 global == selected_correspondence_row_);
      rows.append(row);
      ++global;
    }
  }
  if (main_work_tab_ == 1 && active_calibration_dataset_index_ >= 0 &&
      active_calibration_dataset_index_ <
          static_cast<int>(session_.calibration_datasets.size())) {
    const auto &ds = session_.calibration_datasets[static_cast<std::size_t>(
        active_calibration_dataset_index_)];
    if (pending_correspondence_3d_.has_value()) {
      QVariantMap row;
      row.insert(QStringLiteral("globalIndex"), -2);
      row.insert(QStringLiteral("datasetIndex"),
                 active_calibration_dataset_index_);
      row.insert(QStringLiteral("rowIndex"), -1);
      row.insert(QStringLiteral("datasetId"), QString::fromStdString(ds.id));
      row.insert(QStringLiteral("x"), pending_correspondence_3d_->x);
      row.insert(QStringLiteral("y"), pending_correspondence_3d_->y);
      row.insert(QStringLiteral("z"), pending_correspondence_3d_->z);
      row.insert(QStringLiteral("editable"), true);
      row.insert(QStringLiteral("selected"), false);
      row.insert(QStringLiteral("pendingPick"), true);
      row.insert(QStringLiteral("pendingKind"), QStringLiteral("3d"));
      rows.append(row);
    }
    if (pending_correspondence_2d_.has_value()) {
      QVariantMap row;
      row.insert(QStringLiteral("globalIndex"), -1);
      row.insert(QStringLiteral("datasetIndex"),
                 active_calibration_dataset_index_);
      row.insert(QStringLiteral("rowIndex"), -1);
      row.insert(QStringLiteral("datasetId"), QString::fromStdString(ds.id));
      row.insert(QStringLiteral("u"), pending_correspondence_2d_->first);
      row.insert(QStringLiteral("v"), pending_correspondence_2d_->second);
      row.insert(QStringLiteral("editable"), true);
      row.insert(QStringLiteral("selected"), false);
      row.insert(QStringLiteral("pendingPick"), true);
      row.insert(QStringLiteral("pendingKind"), QStringLiteral("image"));
      rows.append(row);
    }
  }
  return rows;
}

/// AppController::canComputeInitialAlignment implementation.
bool AppController::canComputeInitialAlignment() const {
  return initialAlignmentBlockReason().isEmpty();
}

QString AppController::initialAlignmentBlockReason() const {
  if (session_.camera.intrinsics.empty() || (initial_alignment_method_ == 0 && session_.camera.intrinsics.size() != 4)) {
    return QStringLiteral("Load camera intrinsics to compute initial alignment.");
  }
  if (initial_alignment_method_ == 1) {
    if (!clc::automatic_alignment_available()) return QStringLiteral("Automatic matching is not enabled in this build.");
    QString model_path = automaticModelDirectory();
    if (QDir::isRelativePath(model_path)) model_path = QDir(session_directory_).absoluteFilePath(model_path);
    QDir models(model_path);
    if (!models.exists(QStringLiteral("aliked.onnx")) || !models.exists(QStringLiteral("lightglue.onnx")) ||
        !models.exists(QStringLiteral("model_contract.json")))
      return QStringLiteral("Download the automatic alignment models first.");
    return {};
  }
  const int count = correspondenceCount();
  if (count < 3) {
    return QStringLiteral("Complete at least 3 image and 3D point pairs (%1 completed).")
        .arg(count);
  }
  return {};
}

/// Update Selected Correspondence Row (QML property backing).
void AppController::setSelectedCorrespondenceRow(int global_row) {
  selected_correspondence_row_ = global_row;
  emit correspondencesChanged();
}

/// AppController::deleteCorrespondenceRow implementation.
void AppController::deleteCorrespondenceRow(int global_row) {
  if (worker_running_) return;
  if (main_work_tab_ != 1) {
    return;
  }
  if (global_row == -1) {
    pending_correspondence_2d_.reset();
    selected_correspondence_row_ = -1;
    emit correspondencesChanged();
    qCInfo(lcClcLabeling) << "pending image pick removed";
    setStatus(QStringLiteral("Removed pending image pick"));
    return;
  }
  if (global_row == -2) {
    pending_correspondence_3d_.reset();
    selected_correspondence_row_ = -1;
    emit correspondencesChanged();
    qCInfo(lcClcLabeling) << "pending 3D pick removed";
    setStatus(QStringLiteral("Removed pending 3D pick"));
    return;
  }
  if (global_row < 0) {
    return;
  }
  int cursor = 0;
  for (int di = 0; di < static_cast<int>(session_.calibration_datasets.size());
       ++di) {
    auto &ds = session_.calibration_datasets[static_cast<std::size_t>(di)];
    const int count = static_cast<int>(ds.correspondences.size());
    if (global_row >= cursor && global_row < cursor + count) {
      const int local = global_row - cursor;
      if (di != active_calibration_dataset_index_) {
        setStatus(QStringLiteral(
            "Switch to that dataset to delete its correspondences"));
        return;
      }
      ds.correspondences.erase(ds.correspondences.begin() + local);
      selected_correspondence_row_ = -1;
      pending_correspondence_3d_.reset();
      pending_correspondence_2d_.reset();
      emit correspondencesChanged();
      qCInfo(lcClcLabeling).noquote()
          << QStringLiteral("correspondence deleted dataset=%1 local_row=%2 "
                            "remaining=%3")
                 .arg(QString::fromStdString(ds.id))
                 .arg(local)
                 .arg(correspondenceCount());
      setStatus(QStringLiteral("Correspondence removed (%1 remaining)")
                    .arg(correspondenceCount()));
      return;
    }
    cursor += count;
  }
  setStatus(QStringLiteral("Could not delete correspondence (row not found)"));
}

QUrl AppController::cameraPreviewSource() const {
  const auto path = imagePath();
  if (path.isEmpty()) return {};
  QUrl source = QUrl::fromLocalFile(path);
  QUrlQuery query;
  query.addQueryItem(QStringLiteral("revision"), QString::number(camera_preview_revision_));
  source.setQuery(query);
  return source;
}

/// Recompute and push Camera Preview to the UI or viewer.
void AppController::refreshCameraPreview() {
  pending_linked_preview_path_.clear();
  camera_preview_ = loadCameraPreview(imagePath());
  emit cameraPreviewChanged();
  emit cameraPreviewSourceChanged();
}

/// Update Intrinsics Path (QML property backing).
void AppController::setIntrinsicsPath(const QString &path) {
  const QString normalized = QFileInfo(path).absoluteFilePath();
  if (QString::fromStdString(session_.intrinsics_path) == normalized) {
    return;
  }
  session_.intrinsics_path = normalized.toStdString();
  emit sessionPathsChanged();
}

/// AppController::repopulateActiveDatasetPcdCatalogIfEmpty implementation.
bool AppController::repopulateActiveDatasetPcdCatalogIfEmpty() {
  auto &dataset = activeDatasetEntry();
  if (!dataset.pcd_paths.empty()) {
    return true;
  }
  if (dataset.cloud_directory.empty()) {
    return false;
  }

  int ref_w = 0;
  int ref_h = 0;
  const auto scan = clc::scan_pcd_source(dataset.cloud_directory, 0, 0);
  if (!scan.error.empty()) {
    dataset.pcd_paths.clear();
    dataset.geometry_error = true;
    fusion_blocked_ = true;
    fusion_block_reason_ = QString::fromStdString(scan.error);
    setStatus(fusion_block_reason_);
    emit pcdCatalogChanged();
    emit calibrationDatasetsChanged();
    return false;
  }

  dataset.pcd_paths = scan.paths;
  clc::sync_calibration_dataset_identity(dataset);
  std::string image_time_err;
  if (dataset.recording_id.empty() && !clc::validate_dataset_image_first_scan_time(dataset, image_time_err)) {
    dataset.geometry_error = true;
    fusion_blocked_ = true;
    fusion_block_reason_ = QString::fromStdString(image_time_err);
    setStatus(fusion_block_reason_);
  } else {
    dataset.geometry_error = false;
  }
  clc::sync_dataset_fusion_status(dataset);

  emit pcdCatalogChanged();
  emit calibrationDatasetsChanged();
  return !dataset.pcd_paths.empty();
}

/// Recompute and push Pcd Catalog to the UI or viewer.
void AppController::refreshPcdCatalog() {
  fusion_blocked_ = false;
  fusion_block_reason_.clear();
  if (main_work_tab_ == 3) {
    session_.ensurePrimaryInspection();
  } else if (session_.calibration_datasets.empty()) {
    emit pcdCatalogChanged();
    return;
  }
  auto &dataset = activeDatasetEntry();
  if (dataset.cloud_directory.empty()) {
    dataset.pcd_paths.clear();
    clc::sync_calibration_dataset_identity(dataset);
    emit pcdCatalogChanged();
    return;
  }

  dataset.pcd_paths.clear();
  if (!repopulateActiveDatasetPcdCatalogIfEmpty()) {
    return;
  }

  dataset.fused_cloud_path.clear();
  dataset.fusion_complete = false;
  clc::sync_dataset_fusion_status(dataset);
  activateScanMaskForActiveDataset();
  if (main_work_tab_ != 3) {
    calibration_fused_cloud_memory_cache_.erase(active_calibration_dataset_index_);
  }
  clearFusedCloudCache();
  setStatus(QStringLiteral("Found %1 PCD files (%2×%3)")
                .arg(static_cast<int>(dataset.pcd_paths.size()))
                .arg(session_.reference_scan_width)
                .arg(session_.reference_scan_height));
  qCInfo(lcClcDataset).noquote()
      << QStringLiteral("PCD catalog refreshed for active dataset[%1] id=%2: "
                        "%3 files (%4×%5)")
             .arg(main_work_tab_ == 3 ? 0 : active_calibration_dataset_index_)
             .arg(QString::fromStdString(dataset.id))
             .arg(static_cast<int>(dataset.pcd_paths.size()))
             .arg(session_.reference_scan_width)
             .arg(session_.reference_scan_height);
  refreshRangeImage();
  refreshPreviewInViewer();
}

/// Recompute and push Preview In Viewer to the UI or viewer.
void AppController::refreshPreviewInViewer() { loadActiveDatasetCloudToViewer(); }

/// AppController::maskWidth implementation.
int AppController::maskWidth() const { return maskRasterWidth(); }

/// AppController::maskHeight implementation.
int AppController::maskHeight() const { return maskRasterHeight(); }

bool AppController::scanMaskActive() const {
  return std::any_of(global_mask_pixels_.begin(), global_mask_pixels_.end(),
                     [](std::uint8_t value) { return value != 255; });
}

/// AppController::maskPreview implementation.
QByteArray AppController::maskPreview() const {
  const int w = maskRasterWidth();
  const int h = maskRasterHeight();
  if (w <= 0 || h <= 0) {
    return {};
  }
  const std::size_t n = static_cast<std::size_t>(w * h);
  std::vector<std::uint8_t> preview;
  if (global_mask_pixels_.size() == n) {
    preview = global_mask_pixels_;
  } else {
    preview.assign(n, 255);
  }
  if (range_image_.range.size() == n) {
    for (std::size_t i = 0; i < n; ++i) {
      const float distance = range_image_.range[i];
      if ((session_.global_mask.min_range > 0 && distance < session_.global_mask.min_range) ||
          (session_.global_mask.max_range > 0 && distance > session_.global_mask.max_range)) {
        preview[i] = 0;
      }
    }
  }
  if (mask_polygon_pending_ && pending_mask_polygon_.vertices.size() >= 3) {
    const std::vector<std::uint8_t> pending_interior =
        clc::rasterize_mask(w, h, {pending_mask_polygon_}, false);
    if (pending_interior.size() == n) {
      for (std::size_t i = 0; i < n; ++i) {
        if (pending_interior[i] == 0) {
          preview[i] = 0;
        }
      }
    }
  }
  return QByteArray(reinterpret_cast<const char *>(preview.data()),
                    static_cast<int>(preview.size()));
}

/// Update Range Colormap Min (QML property backing).
void AppController::setRangeColormapMin(double v) {
  if (qFuzzyCompare(range_colormap_min_, v)) {
    return;
  }
  range_colormap_min_ = v;
  refreshRangeImage();
}

/// Update Range Colormap Max (QML property backing).
void AppController::setRangeColormapMax(double v) {
  if (qFuzzyCompare(range_colormap_max_, v)) {
    return;
  }
  range_colormap_max_ = v;
  refreshRangeImage();
}

/// Update Range Channel (QML property backing).
void AppController::setRangeChannel(int channel) {
  if (range_channel_ == channel) {
    return;
  }
  range_channel_ = channel;
  refreshRangeImage();
}

/// Update Range YStretch (QML property backing).
void AppController::setRangeYStretch(double stretch) {
  stretch = std::clamp(stretch, 1.0, 8.0);
  if (qFuzzyCompare(range_y_stretch_, stretch)) {
    return;
  }
  range_y_stretch_ = stretch;
  refreshRangeImage();
  emit rangeYStretchChanged();
}

/// Update Viewer Colormap Min (QML property backing).
void AppController::setViewerColormapMin(double v) {
  previewViewerColormapRange(v, viewer_colormap_max_);
}

/// Update Viewer Colormap Max (QML property backing).
void AppController::setViewerColormapMax(double v) {
  previewViewerColormapRange(viewer_colormap_min_, v);
}

/// AppController::applyViewerScalarRangeToItem implementation.
void AppController::applyViewerScalarRangeToItem() {
  if (auto *item = qobject_cast<psiviz::PointCloudItem *>(viewer_)) {
    item->setScalarMin(viewer_colormap_min_);
    item->setScalarMax(viewer_colormap_max_);
  }
}

/// AppController::previewViewerColormapRange implementation.
void AppController::previewViewerColormapRange(double min_v, double max_v) {
  if (max_v < min_v) {
    std::swap(min_v, max_v);
  }
  viewer_colormap_min_ = min_v;
  viewer_colormap_max_ = max_v;
  emit viewerColormapChanged();
  applyViewerScalarRangeToItem();
}

/// AppController::commitViewerColormapRange implementation.
void AppController::commitViewerColormapRange(double min_v, double max_v) {
  viewer_colormap_debounce_.stop();
  previewViewerColormapRange(min_v, max_v);
}

/// React to Viewer Colormap Debounce.
void AppController::onViewerColormapDebounce() {
  applyViewerScalarRangeToItem();
}

/// AppController::previewRangeColormapRange implementation.
void AppController::previewRangeColormapRange(double min_v, double max_v) {
  if (max_v < min_v) {
    std::swap(min_v, max_v);
  }
  range_colormap_min_ = min_v;
  range_colormap_max_ = max_v;
  emit rangeImageChanged();
  refreshRangeImageDisplay();
  range_colormap_debounce_.start();
}

/// AppController::commitRangeColormapRange implementation.
void AppController::commitRangeColormapRange(double min_v, double max_v) {
  range_colormap_debounce_.stop();
  previewRangeColormapRange(min_v, max_v);
}

/// React to Range Colormap Debounce.
void AppController::onRangeColormapDebounce() { refreshRangeImageDisplay(); }

/// Update Viewer Scalar Channel (QML property backing).
void AppController::setViewerScalarChannel(int channel) {
  if (viewer_scalar_channel_ == channel) {
    return;
  }
  viewer_scalar_channel_ = channel;
  if (!fused_cloud_.points.empty()) {
    refreshViewerColormapBounds();
  }
  emit viewerColormapChanged();
  if (!fused_cloud_.points.empty()) {
    if (usesLinkedProjection() && !viewer_recording_cloud_.expired()) {
      refreshLinkedImageFiles();
      uploadDenseCloudToViewer(fused_cloud_, false, false);
    } else {
      uploadFusedCloudToViewer();
    }
  } else {
    uploadPreviewScanToViewer();
  }
}

/// Update Fusion Voxel Resolution (QML property backing).
void AppController::setFusionVoxelResolution(double v) {
  if (worker_running_) return;
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    auto &ds = activeDatasetEntry();
    if (qFuzzyCompare(ds.fusion_params.voxel_resolution, v)) {
      return;
    }
    ds.fusion_params.voxel_resolution = v;
    session_.fusion_params = ds.fusion_params;
  } else if (qFuzzyCompare(session_.fusion_params.voxel_resolution, v)) {
    return;
  } else {
    session_.fusion_params.voxel_resolution = v;
  }
  updateRecordingSettings();
  emit fusionParamsChanged();
}

/// Update Fusion Num Threads (QML property backing).
void AppController::setFusionNumThreads(int n) {
  if (worker_running_) return;
  const int clamped = std::max(1, n);
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    auto &ds = activeDatasetEntry();
    if (ds.fusion_params.num_threads == clamped) {
      return;
    }
    ds.fusion_params.num_threads = clamped;
    session_.fusion_params = ds.fusion_params;
  } else if (session_.fusion_params.num_threads == clamped) {
    return;
  } else {
    session_.fusion_params.num_threads = clamped;
  }
  updateRecordingSettings();
  emit fusionParamsChanged();
}

/// Update Fusion Max Correspondence (QML property backing).
void AppController::setFusionMaxCorrespondence(double v) {
  if (worker_running_) return;
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    auto &ds = activeDatasetEntry();
    if (qFuzzyCompare(ds.fusion_params.max_correspondence_distance, v)) {
      return;
    }
    ds.fusion_params.max_correspondence_distance = v;
    session_.fusion_params = ds.fusion_params;
  } else if (qFuzzyCompare(session_.fusion_params.max_correspondence_distance,
                           v)) {
    return;
  } else {
    session_.fusion_params.max_correspondence_distance = v;
  }
  updateRecordingSettings();
  emit fusionParamsChanged();
}

/// Update Fusion KNeighbors (QML property backing).
void AppController::setFusionKNeighbors(int n) {
  if (worker_running_) return;
  const int clamped = std::max(2, n);
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    auto &ds = activeDatasetEntry();
    if (ds.fusion_params.k_neighbors == clamped) {
      return;
    }
    ds.fusion_params.k_neighbors = clamped;
    session_.fusion_params = ds.fusion_params;
  } else if (session_.fusion_params.k_neighbors == clamped) {
    return;
  } else {
    session_.fusion_params.k_neighbors = clamped;
  }
  updateRecordingSettings();
  emit fusionParamsChanged();
}

/// Update Fusion Backend (QML property backing).
void AppController::setFusionBackend(int backend) {
  if (worker_running_) return;
  const auto value = backend == 1
                         ? glim_cloud_fusion::FusionBackend::GlimSlam
                         : glim_cloud_fusion::FusionBackend::CtIntegrator;
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    auto &ds = activeDatasetEntry();
    if (ds.fusion_params.backend == value) {
      return;
    }
    ds.fusion_params.backend = value;
    session_.fusion_params = ds.fusion_params;
  } else if (session_.fusion_params.backend == value) {
    return;
  } else {
    session_.fusion_params.backend = value;
  }
  updateRecordingSettings();
  emit fusionParamsChanged();
}

/// Update Fusion Target Num Points (QML property backing).
void AppController::setFusionTargetNumPoints(int n) {
  if (worker_running_) return;
  const int clamped = std::max(100, n);
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    auto &ds = activeDatasetEntry();
    if (ds.fusion_params.target_num_points == clamped) {
      return;
    }
    ds.fusion_params.target_num_points = clamped;
    session_.fusion_params = ds.fusion_params;
  } else if (session_.fusion_params.target_num_points == clamped) {
    return;
  } else {
    session_.fusion_params.target_num_points = clamped;
  }
  updateRecordingSettings();
  emit fusionParamsChanged();
}

/// Update Fusion Min Distance (QML property backing).
void AppController::setFusionMinDistance(double v) {
  if (worker_running_) return;
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    auto &ds = activeDatasetEntry();
    if (qFuzzyCompare(ds.fusion_params.min_distance, v)) {
      return;
    }
    ds.fusion_params.min_distance = v;
    session_.fusion_params = ds.fusion_params;
  } else if (qFuzzyCompare(session_.fusion_params.min_distance, v)) {
    return;
  } else {
    session_.fusion_params.min_distance = v;
  }
  updateRecordingSettings();
  emit fusionParamsChanged();
}

/// Update Fusion Integrator Ivox Resolution (QML property backing).
void AppController::setFusionIntegratorIvoxResolution(double v) {
  if (worker_running_) return;
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    auto &ds = activeDatasetEntry();
    if (qFuzzyCompare(ds.fusion_params.integrator_ivox_resolution, v)) {
      return;
    }
    ds.fusion_params.integrator_ivox_resolution = v;
    session_.fusion_params = ds.fusion_params;
  } else if (qFuzzyCompare(session_.fusion_params.integrator_ivox_resolution,
                           v)) {
    return;
  } else {
    session_.fusion_params.integrator_ivox_resolution = v;
  }
  updateRecordingSettings();
  emit fusionParamsChanged();
}

/// Update Fusion Integrator Ivox Min Points Dist (QML property backing).
void AppController::setFusionIntegratorIvoxMinPointsDist(double v) {
  if (worker_running_) return;
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    auto &ds = activeDatasetEntry();
    if (qFuzzyCompare(ds.fusion_params.integrator_ivox_min_points_dist, v)) {
      return;
    }
    ds.fusion_params.integrator_ivox_min_points_dist = v;
    session_.fusion_params = ds.fusion_params;
  } else if (qFuzzyCompare(
                 session_.fusion_params.integrator_ivox_min_points_dist, v)) {
    return;
  } else {
    session_.fusion_params.integrator_ivox_min_points_dist = v;
  }
  updateRecordingSettings();
  emit fusionParamsChanged();
}

/// Update Fusion Ivox Resolution (QML property backing).
void AppController::setFusionIvoxResolution(double v) {
  if (worker_running_) return;
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    auto &ds = activeDatasetEntry();
    if (qFuzzyCompare(ds.fusion_params.ivox_resolution, v)) {
      return;
    }
    ds.fusion_params.ivox_resolution = v;
    session_.fusion_params = ds.fusion_params;
  } else if (qFuzzyCompare(session_.fusion_params.ivox_resolution, v)) {
    return;
  } else {
    session_.fusion_params.ivox_resolution = v;
  }
  updateRecordingSettings();
  emit fusionParamsChanged();
}

/// Update Fusion Lm Max Iterations (QML property backing).
void AppController::setFusionLmMaxIterations(int n) {
  if (worker_running_) return;
  const int clamped = std::max(1, n);
  if ((main_work_tab_ == 3 || !session_.calibration_datasets.empty())) {
    auto &ds = activeDatasetEntry();
    if (ds.fusion_params.lm_max_iterations == clamped) {
      return;
    }
    ds.fusion_params.lm_max_iterations = clamped;
    session_.fusion_params = ds.fusion_params;
  } else if (session_.fusion_params.lm_max_iterations == clamped) {
    return;
  } else {
    session_.fusion_params.lm_max_iterations = clamped;
  }
  updateRecordingSettings();
  emit fusionParamsChanged();
}

/// AppController::calibrationMaxOuterIterations implementation.
int AppController::calibrationMaxOuterIterations() const {
  return session_.calibration_params.max_outer_iterations;
}

/// AppController::calibrationMaxInnerIterations implementation.
int AppController::calibrationMaxInnerIterations() const {
  return session_.calibration_params.max_inner_iterations;
}

/// AppController::calibrationNumThreads implementation.
int AppController::calibrationNumThreads() const {
  return session_.calibration_params.num_threads;
}

/// AppController::calibrationDeltaTransThresh implementation.
double AppController::calibrationDeltaTransThresh() const {
  return session_.calibration_params.delta_trans_thresh;
}

/// AppController::calibrationDeltaRotDeg implementation.
double AppController::calibrationDeltaRotDeg() const {
  return session_.calibration_params.delta_rot_thresh * 180.0 / M_PI;
}

/// AppController::calibrationDisableZBufferCulling implementation.
bool AppController::calibrationDisableZBufferCulling() const {
  return session_.calibration_params.disable_z_buffer_culling;
}

/// AppController::calibrationNidBins implementation.
int AppController::calibrationNidBins() const {
  return session_.calibration_params.nid_bins;
}

/// AppController::calibrationRegistrationType implementation.
int AppController::calibrationRegistrationType() const {
  return session_.calibration_params.registration_type ==
                 vlcal::RegistrationType::NID_NELDER_MEAD
             ? 1
             : 0;
}

/// AppController::calibrationNelderMeadInitStep implementation.
double AppController::calibrationNelderMeadInitStep() const {
  return session_.calibration_params.nelder_mead_init_step;
}

/// AppController::calibrationNelderMeadConvergence implementation.
double AppController::calibrationNelderMeadConvergence() const {
  return session_.calibration_params.nelder_mead_convergence_criteria;
}

/// Update Calibration Max Outer Iterations (QML property backing).
void AppController::setCalibrationMaxOuterIterations(int v) {
  const int clamped = std::max(1, v);
  if (session_.calibration_params.max_outer_iterations == clamped) {
    return;
  }
  session_.calibration_params.max_outer_iterations = clamped;
  emit calibrationParamsChanged();
}

/// Update Calibration Max Inner Iterations (QML property backing).
void AppController::setCalibrationMaxInnerIterations(int v) {
  const int clamped = std::max(1, v);
  if (session_.calibration_params.max_inner_iterations == clamped) {
    return;
  }
  session_.calibration_params.max_inner_iterations = clamped;
  emit calibrationParamsChanged();
}

/// Update Calibration Num Threads (QML property backing).
void AppController::setCalibrationNumThreads(int v) {
  const int clamped = std::max(1, v);
  if (session_.calibration_params.num_threads == clamped) {
    return;
  }
  session_.calibration_params.num_threads = clamped;
  emit calibrationParamsChanged();
}

/// Update Calibration Delta Trans Thresh (QML property backing).
void AppController::setCalibrationDeltaTransThresh(double v) {
  if (qFuzzyCompare(session_.calibration_params.delta_trans_thresh, v)) {
    return;
  }
  session_.calibration_params.delta_trans_thresh = v;
  emit calibrationParamsChanged();
}

/// Update Calibration Delta Rot Deg (QML property backing).
void AppController::setCalibrationDeltaRotDeg(double v) {
  const double rad = v * M_PI / 180.0;
  if (qFuzzyCompare(session_.calibration_params.delta_rot_thresh, rad)) {
    return;
  }
  session_.calibration_params.delta_rot_thresh = rad;
  emit calibrationParamsChanged();
}

/// Update Calibration Disable ZBuffer Culling (QML property backing).
void AppController::setCalibrationDisableZBufferCulling(bool v) {
  if (session_.calibration_params.disable_z_buffer_culling == v) {
    return;
  }
  session_.calibration_params.disable_z_buffer_culling = v;
  emit calibrationParamsChanged();
}

/// Update Calibration Nid Bins (QML property backing).
void AppController::setCalibrationNidBins(int v) {
  const int clamped = std::max(2, v);
  if (session_.calibration_params.nid_bins == clamped) {
    return;
  }
  session_.calibration_params.nid_bins = clamped;
  emit calibrationParamsChanged();
}

/// Update Calibration Registration Type (QML property backing).
void AppController::setCalibrationRegistrationType(int v) {
  const auto reg = (v == 1) ? vlcal::RegistrationType::NID_NELDER_MEAD
                            : vlcal::RegistrationType::NID_BFGS;
  if (session_.calibration_params.registration_type == reg) {
    return;
  }
  session_.calibration_params.registration_type = reg;
  emit calibrationParamsChanged();
}

/// Update Calibration Nelder Mead Init Step (QML property backing).
void AppController::setCalibrationNelderMeadInitStep(double v) {
  if (qFuzzyCompare(session_.calibration_params.nelder_mead_init_step, v)) {
    return;
  }
  session_.calibration_params.nelder_mead_init_step = v;
  emit calibrationParamsChanged();
}

/// Update Calibration Nelder Mead Convergence (QML property backing).
void AppController::setCalibrationNelderMeadConvergence(double v) {
  if (qFuzzyCompare(
          session_.calibration_params.nelder_mead_convergence_criteria, v)) {
    return;
  }
  session_.calibration_params.nelder_mead_convergence_criteria = v;
  emit calibrationParamsChanged();
}

/// Recompute and push Viewer Colors to the UI or viewer.
void AppController::refreshViewerColors() { applyViewerScalarRangeToItem(); }

/// AppController::invalidateProjectionImageCache implementation.
void AppController::invalidateProjectionImageCache() {
  projection_image_.release();
  projection_image_path_.clear();
}

/// AppController::clearFusedCloudCache implementation.
void AppController::clearFusedCloudCache() {
  fused_cloud_ = {};
  fused_cloud_dataset_index_.reset();
  fused_cloud_is_inspection_ = false;
  if (!viewer_recording_id_.empty()) clearViewerPointCloud();
}

/// AppController::clearCalibrationFusedCloudMemoryCache implementation.
void AppController::clearCalibrationFusedCloudMemoryCache() {
  calibration_fused_cloud_memory_cache_.clear();
}

void AppController::reindexCalibrationCloudCache(const std::vector<clc::DatasetEntry>& previous) {
  decltype(calibration_fused_cloud_memory_cache_) reindexed;
  for (auto& [old_index, cloud] : calibration_fused_cloud_memory_cache_) {
    if (old_index < 0 || old_index >= static_cast<int>(previous.size())) continue;
    const auto& id = previous[old_index].id;
    const auto it = std::find_if(session_.calibration_datasets.begin(), session_.calibration_datasets.end(),
        [&](const auto& dataset) { return dataset.id == id && dataset.recording_id.empty(); });
    if (it != session_.calibration_datasets.end()) {
      reindexed.emplace(static_cast<int>(it - session_.calibration_datasets.begin()), std::move(cloud));
    }
  }
  calibration_fused_cloud_memory_cache_ = std::move(reindexed);
}

/// AppController::stashActiveCalibrationFusedCloudInMemoryCache implementation.
void AppController::stashActiveCalibrationFusedCloudInMemoryCache() {
  if (fused_cloud_is_inspection_ || fused_cloud_.points.empty() ||
      !fused_cloud_dataset_index_.has_value()) {
    return;
  }
  if (*fused_cloud_dataset_index_ >= 0 &&
      *fused_cloud_dataset_index_ < static_cast<int>(session_.calibration_datasets.size()) &&
      !session_.calibration_datasets[*fused_cloud_dataset_index_].recording_id.empty()) return;
  calibration_fused_cloud_memory_cache_[*fused_cloud_dataset_index_] = fused_cloud_;
}

/// AppController::restoreCalibrationFusedCloudFromMemoryCache implementation.
bool AppController::restoreCalibrationFusedCloudFromMemoryCache(int dataset_index) {
  if (dataset_index < 0) {
    return false;
  }
  const auto cached =
      calibration_fused_cloud_memory_cache_.find(dataset_index);
  if (cached == calibration_fused_cloud_memory_cache_.end() ||
      cached->second.points.empty()) {
    return false;
  }
  fused_cloud_ = cached->second;
  fused_cloud_dataset_index_ = dataset_index;
  fused_cloud_is_inspection_ = false;
  return true;
}

/// AppController::fusedCloudBelongsToActiveContext implementation.
bool AppController::fusedCloudBelongsToActiveContext() const {
  if (fused_cloud_.points.empty() || !fused_cloud_dataset_index_.has_value()) {
    return false;
  }
  if (main_work_tab_ == 3) {
    return fused_cloud_is_inspection_ && *fused_cloud_dataset_index_ == active_inspection_dataset_index_;
  }
  return !fused_cloud_is_inspection_ &&
         *fused_cloud_dataset_index_ == active_calibration_dataset_index_;
}

/// Create or validate Projection Image For Active Dataset before continuing.
bool AppController::ensureProjectionImageForActiveDataset() {
  if (main_work_tab_ == 3) {
    session_.ensurePrimaryInspection();
  } else if (session_.calibration_datasets.empty()) {
    invalidateProjectionImageCache();
    return false;
  }
  const std::string image_path = activeDatasetEntry().image_path;
  if (image_path.empty()) {
    invalidateProjectionImageCache();
    return false;
  }
  if (projection_image_path_ == image_path && !projection_image_.empty()) {
    return true;
  }
  projection_image_.release();
  projection_image_ = cv::imread(image_path, cv::IMREAD_COLOR);
  projection_image_path_ = image_path;
  return !projection_image_.empty();
}

/// Remove loaded point cloud buffers from the shared 3D viewer.
void AppController::clearViewerPointCloud() {
  cancelLinkedProjection();
  viewer_positions_.clear();
  viewer_scalars_.clear();
  viewer_rgb_.clear();
  viewer_recording_id_.clear();
  viewer_recording_cloud_.reset();
  viewer_world_from_lidar_ = clc::Mat4d::identity();
  viewer_recording_pose_valid_ = false;
  viewer_color_points_valid_ = false;
  setPointCount(0);
  if (auto *item = qobject_cast<psiviz::PointCloudItem *>(viewer_)) {
    item->setPointCloudData({}, {}, {});
    item->clearSphereMarkers();
  }
  refreshViewerAnnotationState();
}

/// Reset Calibration Dataset Visuals to empty defaults.
void AppController::clearCalibrationDatasetVisuals() {
  invalidateProjectionImageCache();
  clearCalibrationFusedCloudMemoryCache();
  clearFusedCloudCache();
  range_image_ = {};
  range_image_display_ = {};
  emit rangeImageChanged();
  clearViewerPointCloud();
  refreshCameraPreview();
}

/// AppController::resetSessionStructuredScanState implementation.
void AppController::resetSessionStructuredScanState() {
  clc::reset_session_structured_scan_reference(session_);
  fusion_blocked_ = false;
  mask_ops_.clear();
  pending_mask_polygon_ = {};
  setMaskPolygonPending(false);
  global_mask_pixels_.clear();
  emit maskChanged();
}

void AppController::rememberActiveScanMask() {
  auto &mask = session_.global_mask;
  if (mask.width <= 0 || mask.height <= 0) return;
  mask.ops = mask_ops_;
  auto it = std::find_if(session_.scan_masks.begin(), session_.scan_masks.end(),
                         [&](const clc::GlobalMaskMeta &m) { return m.width == mask.width && m.height == mask.height; });
  if (it == session_.scan_masks.end()) session_.scan_masks.push_back(mask);
  else *it = mask;
}

void AppController::activateScanMaskForActiveDataset() {
  rememberActiveScanMask();
  int width = 0, height = 0;
  std::string error;
  auto &ds = activeDatasetEntry();
  fusion_blocked_ = false;
  fusion_block_reason_.clear();
  if (!ds.cloud_directory.empty()) {
    clc::PcdDirectoryScan scan;
    if (ds.recording_id.empty()) {
      scan = clc::scan_pcd_source(ds.cloud_directory, 0, 0);
    } else if (ds.pcd_paths.empty() ||
               !clc::read_pcd_dimensions(ds.pcd_paths.front(), scan.reference_width, scan.reference_height, scan.error)) {
      if (scan.error.empty()) scan.error = "recording has no scans";
    }
    if (!scan.error.empty()) {
      fusion_blocked_ = true;
      ds.geometry_error = true;
      fusion_block_reason_ = QString::fromStdString(scan.error);
      setStatus(fusion_block_reason_);
    } else {
      width = scan.reference_width;
      height = scan.reference_height;
      ds.geometry_error = false;
      std::string time_error;
      if (ds.recording_id.empty() && !clc::validate_dataset_image_first_scan_time(ds, time_error)) {
        ds.geometry_error = true;
        fusion_blocked_ = true;
        fusion_block_reason_ = QString::fromStdString(time_error);
        setStatus(fusion_block_reason_);
      }
    }
  }
  if (!ds.image_path.empty() && !validateImageDimensions(QString::fromStdString(ds.image_path), true)) {
    fusion_blocked_ = true;
    fusion_block_reason_ = status_message_;
  }
  emit pcdCatalogChanged();
  if (width == session_.global_mask.width && height == session_.global_mask.height && width > 0 &&
      (global_mask_pixels_.size() == static_cast<std::size_t>(width * height) ||
       (session_.global_mask.path.empty() && mask_ops_.empty()))) {
    session_.reference_scan_width = width;
    session_.reference_scan_height = height;
    return;
  }
  session_.global_mask = {};
  mask_ops_.clear();
  global_mask_pixels_.clear();
  session_.reference_scan_width = width;
  session_.reference_scan_height = height;
  if (width > 0 && height > 0) {
    auto it = std::find_if(session_.scan_masks.begin(), session_.scan_masks.end(),
                           [&](const clc::GlobalMaskMeta &m) { return m.width == width && m.height == height; });
    if (it != session_.scan_masks.end()) {
      session_.global_mask = *it;
      mask_ops_ = it->ops;
      if (!mask_ops_.empty() || !it->path.empty()) {
        std::string err;
        if (!clc::rasterize_global_mask(*it, session_directory_.toStdString(), global_mask_pixels_, err)) {
          fusion_blocked_ = true;
          fusion_block_reason_ = QString::fromStdString(err);
          setStatus(fusion_block_reason_);
          emit pcdCatalogChanged();
        }
      }
    } else {
      session_.global_mask.width = width;
      session_.global_mask.height = height;
    }
  }
  discardPendingMaskPolygon();
  emit maskChanged();
}

bool AppController::validateImageDimensions(const QString &path, bool ignore_active) {
  QImage image(path);
  if (image.isNull()) { setStatus(QStringLiteral("Cannot read image: %1").arg(path)); return false; }
  const auto *active = &activeDatasetEntry();
  const auto check = [&](const std::vector<clc::DatasetEntry> &datasets) {
    for (const auto &ds : datasets) {
      if (ignore_active && &ds == active && QFileInfo(path).absoluteFilePath() != QString::fromStdString(ds.image_path)) continue;
      if (ds.image_path.empty() || QFileInfo(QString::fromStdString(ds.image_path)).absoluteFilePath() == QFileInfo(path).absoluteFilePath()) continue;
      const QImage other(QString::fromStdString(ds.image_path));
      if (!other.isNull() && other.size() != image.size()) {
        setStatus(QStringLiteral("Image %1 is %2×%3; expected %4×%5 to match %6")
                      .arg(path).arg(image.width()).arg(image.height()).arg(other.width()).arg(other.height())
                      .arg(QString::fromStdString(ds.image_path)));
        return false;
      }
    }
    return true;
  };
  return check(session_.calibration_datasets) && check(session_.inspection_datasets);
}

/// Recompute and push Active Dataset Visuals to the UI or viewer.
void AppController::refreshActiveDatasetVisuals() {
  activateScanMaskForActiveDataset();
  if (main_work_tab_ == 3) {
    session_.ensurePrimaryInspection();
    const std::string image_path = activeDatasetEntry().image_path;
    if (projection_image_path_ != image_path) {
      invalidateProjectionImageCache();
    }
    refreshCameraPreview();
    loadActiveDatasetCloudToViewer();
    return;
  }
  if (session_.calibration_datasets.empty()) {
    clearCalibrationDatasetVisuals();
    return;
  }
  const std::string image_path = activeDatasetEntry().image_path;
  if (projection_image_path_ != image_path) {
    invalidateProjectionImageCache();
  }
  if (!fusedCloudBelongsToActiveContext()) {
    stashActiveCalibrationFusedCloudInMemoryCache();
    clearFusedCloudCache();
  }
  refreshCameraPreview();
  loadActiveDatasetCloudToViewer();
}

/// Copy Color Model From Session between session model and UI.
void AppController::syncColorModelFromSession() {
  const std::string image_path = activeDatasetEntry().image_path;
  if (session_.camera.intrinsics.empty() || image_path.empty() ||
      viewer_positions_.isEmpty()) {
    return;
  }
  if (!ensureProjectionImageForActiveDataset()) {
    return;
  }
  const auto camera =
      camera::create_camera(session_.camera.model, session_.camera.intrinsics,
                            session_.camera.distortion_coeffs);
  color_model_.setCamera(camera);
  color_model_.setImage(projection_image_);

  if (viewer_color_points_valid_) return;

  const int n = viewer_positions_.size() / 3;
  std::vector<clc::Vec3d> points;
  std::vector<double> intensities;
  points.reserve(n);
  intensities.reserve(n);
  for (int i = 0; i < n; ++i) {
    points.push_back({viewer_positions_[i * 3], viewer_positions_[i * 3 + 1], viewer_positions_[i * 3 + 2]});
    intensities.push_back(i < viewer_scalars_.size()
                              ? static_cast<double>(viewer_scalars_[i])
                              : 0.0);
  }
  color_model_.setPoints(points, intensities);
  viewer_color_points_valid_ = true;
}

/// AppController::reprojectViewerCameraRgb implementation.
void AppController::reprojectViewerCameraRgb(bool geometry_changed) {
  if (viewer_positions_.isEmpty()) {
    cancelLinkedProjection();
    return;
  }
  if (usesLinkedProjection()) {
    queueLinkedProjection();
    if (geometry_changed) uploadViewerCloudBuffers(true);
    refreshViewerAnnotationState();
    return;
  }
  cancelLinkedProjection();
  if (!qobject_cast<psiviz::PointCloudItem *>(viewer_)) return;
  syncColorModelFromSession();
  if (!color_model_.ready()) {
    viewer_rgb_.fill(0.f, viewer_positions_.size());
  } else {
    std::vector<float> rgb;
    const auto projection = clc::multiply(session_.T_camera_lidar, clc::inverseRigid(viewer_world_from_lidar_));
    color_model_.projectCameraRgb(projection, rgb);
    viewer_rgb_ = QVector<float>(static_cast<int>(rgb.size()));
    if (!rgb.empty()) {
      std::memcpy(viewer_rgb_.data(), rgb.data(), rgb.size() * sizeof(float));
    }
  }
  uploadViewerCloudBuffers(geometry_changed);
}

void AppController::uploadViewerCloudBuffers(bool geometry_changed) {
  auto* item = qobject_cast<psiviz::PointCloudItem*>(viewer_);
  if (!item) return;
  item->setScalarMin(viewer_colormap_min_);
  item->setScalarMax(viewer_colormap_max_);
  const int point_count = viewer_positions_.size() / 3;
  const bool same_geometry =
      !geometry_changed && item->hasPointCloudContent() &&
      item->pointCloudPointCount() == static_cast<std::uint64_t>(point_count);
  if (same_geometry) {
    item->updatePointCloudScalarsAndColors(viewer_scalars_, viewer_rgb_);
  } else {
    item->setPointCloudData(viewer_positions_, viewer_scalars_, viewer_rgb_);
  }
  syncCorrespondenceMarkers();
}

bool AppController::usesLinkedProjection() const {
  return main_work_tab_ != 3 && !viewer_recording_id_.empty() &&
         !session_.calibration_datasets.empty() && activeDatasetEntry().recording_id == viewer_recording_id_;
}

bool AppController::refreshLinkedImageFiles(const QString& changed_path) {
  std::vector<LinkedImageFile> files;
  for (const auto& dataset : session_.calibration_datasets) {
    if (dataset.recording_id != viewer_recording_id_) continue;
    const QFileInfo file(QString::fromStdString(dataset.image_path));
    files.push_back({file.absoluteFilePath(), file.lastModified(),
                     file.fileTime(QFileDevice::FileMetadataChangeTime), file.size(), file.isReadable()});
  }
  if (changed_path.isEmpty() && files == linked_image_files_) return false;

  const QString active_path = QFileInfo(imagePath()).absoluteFilePath();
  const auto is_active_file = [&](const LinkedImageFile& file) { return file.path == active_path; };
  const auto previous = std::find_if(linked_image_files_.begin(), linked_image_files_.end(), is_active_file);
  const auto current = std::find_if(files.begin(), files.end(), is_active_file);
  const bool active_image_changed = (!active_path.isEmpty() && active_path == changed_path) ||
      (previous != linked_image_files_.end() && current != files.end() && !(*previous == *current));

  linked_image_files_ = std::move(files);
  if (!linked_image_poll_.isActive()) linked_image_poll_.start();
  linked_frustum_images_.clear();
  ++linked_image_revision_;
  updateLinkedImageWatches();
  scheduleLinkedProjection();
  if (active_image_changed) {
    pending_linked_preview_path_ = active_path;
    pending_correspondence_2d_.reset();
    ++camera_preview_revision_;
    emit cameraPreviewSourceChanged();
    emit correspondencesChanged();
  }
  refreshViewerAnnotationState();
  return true;
}

void AppController::updateLinkedImageWatches() {
  QSet<QString> desired;
  for (const auto& file : linked_image_files_) {
    const QFileInfo info(file.path);
    if (info.isFile()) desired.insert(file.path);
    if (file.path.isEmpty()) continue;
    QDir directory = info.absoluteDir();
    while (!directory.exists() && !directory.isRoot()) directory = QFileInfo(directory.absolutePath()).dir();
    desired.insert(directory.absolutePath());
  }
  const auto current = linked_image_watcher_.files() + linked_image_watcher_.directories();
  QStringList remove;
  for (const auto& path : current) {
    if (!desired.remove(path)) remove << path;
  }
  if (!remove.empty()) linked_image_watcher_.removePaths(remove);
  if (!desired.empty()) linked_image_watcher_.addPaths(desired.values());
}

void AppController::queueLinkedProjection() {
  if (!refreshLinkedImageFiles()) scheduleLinkedProjection();
}

void AppController::scheduleLinkedProjection() {
  ++linked_projection_generation_;
  linked_projection_pending_ = true;
  linked_projection_cancelled_ = true;
  linked_projection_debounce_.start();
}

void AppController::cancelLinkedProjection() {
  ++linked_projection_generation_;
  linked_projection_pending_ = false;
  linked_frustum_images_.clear();
  pending_linked_preview_path_.clear();
  linked_projection_debounce_.stop();
  linked_image_poll_.stop();
  linked_projection_cancelled_ = true;
  if (!linked_projection_worker_.joinable()) linked_projection_cache_.reset();
  if (!linked_image_files_.empty()) {
    linked_image_files_.clear();
    ++linked_image_revision_;
    updateLinkedImageWatches();
  }
}

void AppController::startLinkedProjection() {
  if (linked_projection_worker_.joinable() || !linked_projection_pending_) return;
  const auto* recording = recordingForDataset(activeDatasetEntry());
  if (!usesLinkedProjection() || !recording || viewer_positions_.isEmpty()) {
    cancelLinkedProjection();
    return;
  }

  if (refreshLinkedImageFiles()) return;
  LinkedProjectionCache::Request request{viewer_positions_, session_.camera, session_.T_camera_lidar,
                                         *recording, {}, linked_image_files_, linked_image_revision_};
  for (const auto& dataset : session_.calibration_datasets) {
    if (dataset.recording_id != recording->id) continue;
    // The association only needs the selected image and scan indices. The scan
    // paths and poses are shared through the single recording snapshot above.
    auto& snapshot = request.datasets.emplace_back();
    snapshot.id = dataset.id;
    snapshot.image_path = dataset.image_path;
    snapshot.interpolate_pose = dataset.interpolate_pose;
    snapshot.scan_before = dataset.scan_before;
    snapshot.scan_after = dataset.scan_after;
  }

  if (!linked_projection_cache_) linked_projection_cache_ = std::make_unique<LinkedProjectionCache>();
  auto* cache = linked_projection_cache_.get();
  const auto generation = linked_projection_generation_;
  const auto preview_path = pending_linked_preview_path_;
  linked_projection_cancelled_ = false;
  linked_projection_worker_ = std::thread([this, cache, generation, preview_path, request = std::move(request)] {
    LinkedProjectionCache::Result result;
    QImage preview;
    try {
      result = cache->project(request, linked_projection_cancelled_);
      if (!linked_projection_cancelled_.load() && !preview_path.isEmpty()) {
        preview = loadCameraPreview(preview_path);
      }
    } catch (const std::exception& error) {
      result.errors << QStringLiteral("Linked image projection failed: %1").arg(QString::fromUtf8(error.what()));
    }
    QMetaObject::invokeMethod(this, [this, generation, result = std::move(result), preview_path,
                                    preview = std::move(preview)]() mutable {
      linked_projection_worker_.join();
      if (!usesLinkedProjection()) {
        cancelLinkedProjection();
        return;
      }
      if (generation != linked_projection_generation_) {
        if (linked_projection_pending_ && !linked_projection_debounce_.isActive()) startLinkedProjection();
        return;
      }
      if (refreshLinkedImageFiles()) return;

      linked_projection_pending_ = false;
      const bool preview_changed = !preview_path.isEmpty() && preview_path == pending_linked_preview_path_;
      if (preview_changed) {
        camera_preview_ = std::move(preview);
        pending_linked_preview_path_.clear();
      }
      if (result.rgb.size() != viewer_positions_.size()) {
        result.rgb.fill(0.f, viewer_positions_.size());
      }
      viewer_rgb_ = std::move(result.rgb);
      linked_frustum_images_ = std::move(result.frustum_images);
      uploadViewerCloudBuffers(false);
      refreshViewerAnnotationState();
      if (preview_changed) emit cameraPreviewChanged();
      if (!result.errors.empty()) {
        const auto message = result.errors.join(QStringLiteral(" | "));
        qCWarning(lcClcDataset).noquote() << message;
        setStatus(message);
      }
    }, Qt::QueuedConnection);
  });
}

const clc::RecordingEntry* AppController::recordingForDataset(const clc::DatasetEntry& dataset) const {
  if (dataset.recording_id.empty()) return nullptr;
  const auto it = std::find_if(session_.recordings.begin(), session_.recordings.end(),
      [&](const clc::RecordingEntry& recording) { return recording.id == dataset.recording_id; });
  return it == session_.recordings.end() ? nullptr : &*it;
}

bool AppController::recordingDatasetPose(const clc::DatasetEntry& dataset, clc::Mat4d& world_from_lidar,
                                         std::string& error) const {
  const auto* recording = recordingForDataset(dataset);
  if (!recording) {
    error = "recording is missing for dataset: " + dataset.id;
    return false;
  }
  return recordingDatasetPose(dataset, *recording, world_from_lidar, error);
}

bool AppController::recordingDatasetPose(const clc::DatasetEntry& dataset, const clc::RecordingEntry& recording,
                                         clc::Mat4d& world_from_lidar, std::string& error) {
  clc::ScanAssociation association;
  const auto mode = dataset.interpolate_pose ? clc::PoseAssociationMode::Interpolate : clc::PoseAssociationMode::ClosestScan;
  if (!clc::associate_image_with_scans(dataset.image_path, recording.pcd_paths, mode, association, error)) return false;
  if (association.before != dataset.scan_before || association.after != dataset.scan_after) {
    error = "recording scan association changed";
    return false;
  }
  return clc::associated_scan_pose(association, recording.scan_poses, world_from_lidar, error);
}

/// Construct Alignment Input from current session state.
bool AppController::buildAlignmentInput(clc::AlignmentInput &input,
                                        std::string &error) {
  static_assert(
      clc::OptimizerTraits<clc::NidOptimizerProvider>::supports_multi_dataset);
  if (session_.camera.intrinsics.empty()) {
    error = "camera intrinsics required";
    return false;
  }
  input.camera =
      camera::create_camera(session_.camera.model, session_.camera.intrinsics,
                            session_.camera.distortion_coeffs);
  // Seed NID from the last pose shown in the viewer: manual/gizmo alignment and
  // prior NID runs update T_camera_lidar; T_camera_lidar_initial is only the
  // correspondence PnP result and stays stale after reoptimization.
  input.init_T_camera_lidar = session_.T_camera_lidar;
  input.params = session_.calibration_params;

  auto load_fused_for_dataset =
      [&](int ds_index, const clc::DatasetEntry &ds,
          glim_cloud_fusion::DensePointCloud &out) -> bool {
    if (!ds.fused_cloud_path.empty()) {
      std::string err;
      if (clc::load_fused_dense_pcd(ds.fused_cloud_path, out, err)) {
        return !out.points.empty();
      }
    }
    if (fused_cloud_dataset_index_.has_value() &&
        *fused_cloud_dataset_index_ == ds_index && !fused_cloud_.points.empty()) {
      out = fused_cloud_;
      return true;
    }
    const auto cached = calibration_fused_cloud_memory_cache_.find(ds_index);
    if (cached != calibration_fused_cloud_memory_cache_.end() &&
        !cached->second.points.empty()) {
      out = cached->second;
      return true;
    }
    if (ds.pcd_paths.size() == 1) {
      clc::PointXYZITCloud cloud;
      std::string err;
      if (clc::load_pcd_xyzit(ds.pcd_paths.front(), cloud, err, false)) {
        clc::GlobalMaskMeta meta;
        std::vector<std::uint8_t> pixels;
        const auto mask = std::find_if(session_.scan_masks.begin(), session_.scan_masks.end(),
            [&](const clc::GlobalMaskMeta& item) { return item.width == cloud.width && item.height == cloud.height; });
        if (session_.global_mask.width == cloud.width && session_.global_mask.height == cloud.height) {
          meta = session_.global_mask;
          pixels = global_mask_pixels_;
        } else if (mask != session_.scan_masks.end()) {
          meta = *mask;
          if ((!meta.ops.empty() || !meta.path.empty()) &&
              !clc::rasterize_global_mask(meta, session_directory_.toStdString(), pixels, err)) return false;
        }
        const auto filtered = clc::to_lidar_scan_masked(cloud, pixels, 0.0, meta.min_range, meta.max_range);
        out.points.clear();
        out.intensities.clear();
        for (std::size_t i = 0; i < filtered.points.size(); ++i) {
          if (!filtered.keep.empty() && !filtered.keep[i]) continue;
          const auto& p = filtered.points[i];
          out.points.emplace_back(p.x(), p.y(), p.z());
          out.intensities.push_back(i < filtered.intensities.size() ? filtered.intensities[i] : 0.0);
        }
        if (!out.points.empty()) {
          clc::equalize_dense_cloud_intensities(out);
        }
        return !out.points.empty();
      }
    }
    return false;
  };

  int skipped_not_ready = 0;
  for (int ds_index = 0; ds_index < static_cast<int>(session_.calibration_datasets.size());
       ++ds_index) {
    const auto &ds = session_.calibration_datasets[static_cast<std::size_t>(ds_index)];
    if (!calibrationDatasetHasUsableCloud(ds_index)) {
      ++skipped_not_ready;
      qCInfo(lcClcOptimization).noquote()
          << QStringLiteral("alignment input: skip dataset[%1] id=%2 (not ready)")
                 .arg(ds_index)
                 .arg(QString::fromStdString(ds.id));
      continue;
    }
    if (ds.image_path.empty()) {
      continue;
    }
    cv::Mat img = cv::imread(ds.image_path, cv::IMREAD_COLOR);
    if (img.empty()) {
      error = "failed to load dataset image: " + ds.image_path;
      return false;
    }
    vlcal::FrameCPU::Ptr frame;
    if (!ds.recording_id.empty()) {
      const auto* recording = recordingForDataset(ds);
      clc::Mat4d world_from_lidar;
      if (!recording || !recordingDatasetPose(ds, world_from_lidar, error)) return false;
      auto& cached_cloud = recording_cloud_cache_[recording->id];
      if (!cached_cloud) {
        cached_cloud = std::make_shared<glim_cloud_fusion::DensePointCloud>();
        if (!clc::load_fused_dense_pcd(recording->fused_cloud_path, *cached_cloud, error)) {
          recording_cloud_cache_.erase(recording->id);
          return false;
        }
      }
      auto transformed_cloud = *cached_cloud;
      clc::transform_dense_cloud_from_world(transformed_cloud, world_from_lidar);
      frame = clc::dense_cloud_to_nid_frame(transformed_cloud);
    } else {
      glim_cloud_fusion::DensePointCloud dense;
      if (!load_fused_for_dataset(ds_index, ds, dense)) {
        error = "fused cloud missing for dataset: " + ds.id;
        return false;
      }
      frame = clc::dense_cloud_to_nid_frame(dense);
    }
    std::vector<std::uint8_t> image_mask;
    if (!resolveImageMaskForAlignment(ds_index, ds, img.cols, img.rows, image_mask, error)) {
      return false;
    }
    input.images.push_back(img);
    input.image_masks.push_back(std::move(image_mask));
    input.clouds.push_back(frame);
    qCInfo(lcClcOptimization).noquote()
        << QStringLiteral(
               "alignment input: include dataset[%1] id=%2 image=%3 "
               "cloud_points=%4")
               .arg(ds_index)
               .arg(QString::fromStdString(ds.id))
               .arg(QString::fromStdString(ds.image_path))
               .arg(static_cast<qulonglong>(frame->size()));
  }
  if (input.images.empty()) {
    error = "no ready calibration datasets for alignment";
    return false;
  }
  logAlignmentOptimizationInput(input, skipped_not_ready);
  return true;
}

/// Build the dense cloud and RGB buffer currently shown in the 3D viewer for export.
bool AppController::buildViewerExportCloud(glim_cloud_fusion::DensePointCloud &cloud_out,
                                          std::vector<float> &rgb_out) const {
  const int point_count = viewer_positions_.size() / 3;
  if (point_count <= 0) {
    return false;
  }
  cloud_out.points.resize(static_cast<std::size_t>(point_count));
  cloud_out.intensities.resize(static_cast<std::size_t>(point_count));
  const auto lidar_from_world = clc::inverseRigid(viewer_world_from_lidar_);
  for (int i = 0; i < point_count; ++i) {
    const int base = i * 3;
    const auto point = clc::transformPoint(lidar_from_world,
        {viewer_positions_[base], viewer_positions_[base + 1], viewer_positions_[base + 2]});
    cloud_out.points[static_cast<std::size_t>(i)] =
        Eigen::Vector3d(point.x, point.y, point.z);
    cloud_out.intensities[static_cast<std::size_t>(i)] =
        i < viewer_scalars_.size() ? static_cast<double>(viewer_scalars_[i]) : 0.0;
  }
  rgb_out.resize(static_cast<std::size_t>(viewer_rgb_.size()));
  for (int i = 0; i < viewer_rgb_.size(); ++i) {
    rgb_out[static_cast<std::size_t>(i)] = viewer_rgb_[i];
  }
  return rgb_out.size() == cloud_out.points.size() * 3;
}

/// Save Fused Pcd to a user-chosen file path.
QString AppController::exportFusedPcd() {
  const bool linked = usesLinkedProjection();
  const auto generation = linked_projection_generation_;
  const int dataset_index = active_calibration_dataset_index_;
  if (linked) {
    refreshLinkedImageFiles();
    if (linked_projection_pending_) {
      setStatus(QStringLiteral("Camera colors are still updating. Retry the export when projection finishes."));
      return {};
    }
    if (!viewer_recording_pose_valid_) {
      setStatus(QStringLiteral("Cannot export in the active dataset's LiDAR frame because its pose is unavailable."));
      return {};
    }
  } else {
    reprojectViewerCameraRgb();
  }
  glim_cloud_fusion::DensePointCloud export_cloud;
  std::vector<float> rgb;
  if (!buildViewerExportCloud(export_cloud, rgb)) {
    if (linked || fused_cloud_.points.empty()) {
      setStatus(QStringLiteral("No point cloud to export"));
      return {};
    }
    export_cloud = fused_cloud_;
    color_model_.projectCameraRgb(session_.T_camera_lidar, rgb);
  }
  const QString path =
      QFileDialog::getSaveFileName(nullptr, QStringLiteral("Export fused PCD"),
                                   QString(), QStringLiteral("PCD (*.pcd)"));
  if (path.isEmpty()) {
    return {};
  }
  if (linked && usesLinkedProjection()) refreshLinkedImageFiles();
  if (linked && (generation != linked_projection_generation_ || !usesLinkedProjection() ||
                 dataset_index != active_calibration_dataset_index_)) {
    setStatus(QStringLiteral("The linked projection changed during export. Retry the export."));
    return {};
  }
  std::string err;
  if (!clc::save_dense_pcd_rgb(path.toStdString(), export_cloud, rgb, err)) {
    setStatus(QString::fromStdString(err));
    return {};
  }
  setStatus(QStringLiteral("Exported %1").arg(path));
  return path;
}

/// Recompute and push Viewer Colormap Bounds to the UI or viewer.
void AppController::refreshViewerColormapBounds(bool reset_colormap_range) {
  if (fused_cloud_.points.empty()) {
    return;
  }
  float min_v = std::numeric_limits<float>::infinity();
  float max_v = -std::numeric_limits<float>::infinity();
  const int n = static_cast<int>(fused_cloud_.points.size());
  for (int i = 0; i < n; ++i) {
    float s = 0.f;
    switch (viewer_scalar_channel_) {
    case 1:
      s = fused_cloud_.points[i].x();
      break;
    case 2:
      s = fused_cloud_.points[i].y();
      break;
    case 3:
      s = fused_cloud_.points[i].z();
      break;
    default:
      s = i < static_cast<int>(fused_cloud_.intensities.size())
              ? static_cast<float>(fused_cloud_.intensities[i])
              : 0.f;
      break;
    }
    if (!std::isfinite(s)) {
      continue;
    }
    min_v = std::min(min_v, s);
    max_v = std::max(max_v, s);
  }
  if (!std::isfinite(min_v) || !std::isfinite(max_v) || max_v <= min_v) {
    min_v = 0.f;
    max_v = 1.f;
  }
  viewer_data_min_ = min_v;
  viewer_data_max_ = max_v;
  if (reset_colormap_range) {
    viewer_colormap_min_ = min_v;
    viewer_colormap_max_ = max_v;
    viewer_scalar_bounds_valid_ = true;
  }
}

/// Update Mask Polygon Pending (QML property backing).
void AppController::setMaskPolygonPending(bool pending) {
  if (mask_polygon_pending_ == pending) {
    return;
  }
  mask_polygon_pending_ = pending;
  emit maskPolygonPendingChanged();
  emit maskChanged();
}

/// AppController::pendingMaskPolygonVertices implementation.
QVariantList AppController::pendingMaskPolygonVertices() const {
  QVariantList out;
  if (!mask_polygon_pending_) {
    return out;
  }
  for (const auto &v : pending_mask_polygon_.vertices) {
    out.append(QVariant::fromValue(QPointF(v.x, v.y)));
  }
  return out;
}

/// AppController::pendingMaskPolygonNativePoints implementation.
std::vector<QPointF> AppController::pendingMaskPolygonNativePoints() const {
  std::vector<QPointF> out;
  if (!mask_polygon_pending_ || pending_mask_polygon_.vertices.size() < 3) {
    return out;
  }
  out.reserve(pending_mask_polygon_.vertices.size());
  for (const auto &v : pending_mask_polygon_.vertices) {
    out.emplace_back(v.x, v.y);
  }
  return out;
}

/// AppController::maskRasterWidth implementation.
int AppController::maskRasterWidth() const {
  if (session_.reference_scan_width > 0) {
    return session_.reference_scan_width;
  }
  return range_image_.width;
}

/// AppController::maskRasterHeight implementation.
int AppController::maskRasterHeight() const {
  if (session_.reference_scan_height > 0) {
    return session_.reference_scan_height;
  }
  return range_image_.height;
}

/// AppController::rebuildMaskFromOps implementation.
void AppController::rebuildMaskFromOps() {
  const int w = maskRasterWidth();
  const int h = maskRasterHeight();
  if (w <= 0 || h <= 0) {
    emit maskChanged();
    return;
  }
  if (mask_ops_.empty()) {
    global_mask_pixels_.clear();
    session_.global_mask.ops.clear();
    emit maskChanged();
    refreshPreviewCloudFromMask(true);
    return;
  }
  session_.global_mask.ops = mask_ops_;
  session_.global_mask.width = w;
  session_.global_mask.height = h;
  std::string error;
  if (!clc::rasterize_global_mask(session_.global_mask, session_directory_.toStdString(), global_mask_pixels_, error)) {
    fusion_blocked_ = true;
    fusion_block_reason_ = QString::fromStdString(error);
    emit pcdCatalogChanged();
    setStatus(fusion_block_reason_);
    return;
  }
  session_.global_mask.width = w;
  session_.global_mask.height = h;
  session_.global_mask.ops = mask_ops_;
  emit maskChanged();
  refreshPreviewCloudFromMask(true);
}

/// AppController::commitMaskPolygonNative implementation.
void AppController::commitMaskPolygonNative(
    const std::vector<QPointF> &nativeVertices) {
  if (nativeVertices.size() < 3) {
    return;
  }
  const int mask_w = maskRasterWidth();
  const int mask_h = maskRasterHeight();
  const int range_w = range_image_.width;
  const int range_h = range_image_.height;
  const qreal sx =
      (mask_w > 0 && range_w > 0 && mask_w != range_w)
          ? static_cast<qreal>(mask_w) / static_cast<qreal>(range_w)
          : 1.0;
  const qreal sy =
      (mask_h > 0 && range_h > 0 && mask_h != range_h)
          ? static_cast<qreal>(mask_h) / static_cast<qreal>(range_h)
          : 1.0;

  pending_mask_polygon_ = {};
  for (const QPointF &p : nativeVertices) {
    pending_mask_polygon_.vertices.emplace_back(static_cast<float>(p.x() * sx),
                                                static_cast<float>(p.y() * sy));
  }
  setMaskPolygonPending(true);
  setStatus(QStringLiteral("Polygon closed — choose Keep or Remove to apply"));
}

/// AppController::commitMaskPolygon implementation.
void AppController::commitMaskPolygon(const QVariantList &nativeVertices) {
  pending_mask_polygon_ = polygonFromVariantList(nativeVertices);
  if (pending_mask_polygon_.vertices.size() < 3) {
    return;
  }
  setMaskPolygonPending(true);
  setStatus(QStringLiteral("Polygon closed — choose Keep or Remove to apply"));
}

/// AppController::applyPendingMaskKeep implementation.
void AppController::applyPendingMaskKeep() {
  if (worker_running_) return;
  if (!mask_polygon_pending_) {
    return;
  }
  mask_ops_.push_back({pending_mask_polygon_, true});
  pending_mask_polygon_ = {};
  setMaskPolygonPending(false);
  invalidateRecordingsForScanMask(maskRasterWidth(), maskRasterHeight());
  rebuildMaskFromOps();
  setStatus(QStringLiteral("Mask updated (keep region, %1 ops)")
                .arg(static_cast<int>(mask_ops_.size())));
}

/// AppController::applyPendingMaskRemove implementation.
void AppController::applyPendingMaskRemove() {
  if (worker_running_) return;
  if (!mask_polygon_pending_) {
    return;
  }
  mask_ops_.push_back({pending_mask_polygon_, false});
  pending_mask_polygon_ = {};
  setMaskPolygonPending(false);
  invalidateRecordingsForScanMask(maskRasterWidth(), maskRasterHeight());
  rebuildMaskFromOps();
  setStatus(QStringLiteral("Mask updated (remove region, %1 ops)")
                .arg(static_cast<int>(mask_ops_.size())));
}

#ifdef CLC_APP_TESTING
/// AppController::installSyntheticMaskEditorScan implementation.
void AppController::installSyntheticMaskEditorScan(int native_width,
                                                   int native_height,
                                                   double y_stretch) {
  if (native_width < 3 || native_height < 3) {
    return;
  }
  fusion_blocked_ = false;
  session_.reference_scan_width = native_width;
  session_.reference_scan_height = native_height;
  range_image_.width = native_width;
  range_image_.height = native_height;
  const std::size_t n = static_cast<std::size_t>(native_width * native_height);
  range_image_.range.assign(n, 12.f);
  range_image_.intensity.assign(n, 0.5f);
  range_data_min_ = 0.0;
  range_data_max_ = 50.0;
  range_colormap_min_ = 0.0;
  range_colormap_max_ = 50.0;
  range_y_stretch_ = std::max(1.0, y_stretch);
  mask_polygon_pending_ = false;
  pending_mask_polygon_ = {};
  refreshRangeImageDisplay();
  emit maskPolygonPendingChanged();
  emit maskChanged();
}

/// Update Reference Scan Size For Test (QML property backing).
void AppController::setReferenceScanSizeForTest(int width, int height) {
  session_.reference_scan_width = width;
  session_.reference_scan_height = height;
  emit maskChanged();
}
#endif

/// AppController::discardPendingMaskPolygon implementation.
void AppController::discardPendingMaskPolygon() {
  if (!mask_polygon_pending_) {
    return;
  }
  pending_mask_polygon_ = {};
  setMaskPolygonPending(false);
  emit maskChanged();
  setStatus(QStringLiteral("Pending polygon discarded"));
}

/// Reset Mask to empty defaults.
void AppController::clearMask() {
  if (worker_running_) return;
  invalidateRecordingsForScanMask(maskRasterWidth(), maskRasterHeight());
  mask_ops_.clear();
  pending_mask_polygon_ = {};
  setMaskPolygonPending(false);
  global_mask_pixels_.clear();
  session_.global_mask.path.clear();
  session_.global_mask.width = session_.reference_scan_width;
  session_.global_mask.height = session_.reference_scan_height;
  session_.global_mask.ops.clear();
  activateScanMaskForActiveDataset();
  emit maskChanged();
  refreshPreviewCloudFromMask(true);
  setStatus(QStringLiteral("Mask cleared"));
}

/// AppController::saveMask implementation.
bool AppController::saveMask() {
  const int w = session_.reference_scan_width;
  const int h = session_.reference_scan_height;
  if (w <= 0 || h <= 0 ||
      global_mask_pixels_.size() != static_cast<std::size_t>(w * h)) {
    setStatus(
        QStringLiteral("No mask to save (draw polygons or load a mask first)"));
    return false;
  }
  QString dir = session_directory_;
  if (dir.isEmpty()) {
    dir = QFileDialog::getExistingDirectory(
        nullptr, QStringLiteral("Save mask to session folder"));
    if (dir.isEmpty()) {
      return false;
    }
    setSessionDirectory(dir);
  }
  const QString path = dir + QStringLiteral("/scan_mask_%1x%2.png").arg(w).arg(h);
  if (!clc::save_mask_png(path.toStdString(), w, h, global_mask_pixels_)) {
    setStatus(QStringLiteral("Failed to write mask"));
    return false;
  }
  session_.global_mask.path = path.toStdString();
  session_.global_mask.width = w;
  session_.global_mask.height = h;
  emit maskChanged();
  setStatus(QStringLiteral("Mask saved to %1").arg(path));
  return true;
}

/// Load Mask from disk or session.
bool AppController::loadMask() {
  if (worker_running_) return {};
  const int w = session_.reference_scan_width;
  const int h = session_.reference_scan_height;
  if (w <= 0 || h <= 0) {
    setStatus(QStringLiteral("Load structured PCDs before loading a mask"));
    return false;
  }
  QString path = maskPath();
  if (path.isEmpty()) {
    path = browseMaskFile();
    if (path.isEmpty()) {
      return false;
    }
  }
  std::string error;
  if (!clc::load_mask_png(path.toStdString(), w, h, global_mask_pixels_,
                          error)) {
    setStatus(QString::fromStdString(error));
    return false;
  }
  invalidateRecordingsForScanMask(w, h);
  mask_ops_.clear();
  setMaskPolygonPending(false);
  session_.global_mask.path = path.toStdString();
  session_.global_mask.width = w;
  session_.global_mask.height = h;
  emit maskChanged();
  refreshPreviewCloudFromMask(true);
  setStatus(QStringLiteral("Mask loaded"));
  return true;
}

/// AppController::browseMaskFile implementation.
QString AppController::browseMaskFile() {
  if (worker_running_) return {};
  const QString file = QFileDialog::getOpenFileName(
      nullptr, QStringLiteral("Load mask PNG"), session_directory_,
      QStringLiteral("PNG mask (*.png)"));
  if (file.isEmpty()) {
    return QString();
  }
  const int w = session_.reference_scan_width;
  const int h = session_.reference_scan_height;
  if (w <= 0 || h <= 0) {
    setStatus(QStringLiteral("Load structured PCDs before loading a mask"));
    return QString();
  }
  std::string error;
  if (!clc::load_mask_png(file.toStdString(), w, h, global_mask_pixels_,
                          error)) {
    setStatus(QString::fromStdString(error));
    return QString();
  }
  invalidateRecordingsForScanMask(w, h);
  mask_ops_.clear();
  setMaskPolygonPending(false);
  session_.global_mask.path = file.toStdString();
  session_.global_mask.width = w;
  session_.global_mask.height = h;
  emit maskChanged();
  refreshPreviewCloudFromMask(true);
  setStatus(QStringLiteral("Mask loaded"));
  return file;
}

namespace {

QString sanitizedDatasetIdForFilename(const std::string& id) {
  QString safe = QString::fromStdString(id.empty() ? QStringLiteral("dataset").toStdString() : id);
  for (int i = 0; i < safe.size(); ++i) {
    const QChar c = safe[i];
    if (!c.isLetterOrNumber() && c != QLatin1Char('_') && c != QLatin1Char('-')) {
      safe[i] = QLatin1Char('_');
    }
  }
  return safe;
}

QString defaultImageMaskPathInSession(const QString& session_dir, const std::string& dataset_id) {
  return QDir(session_dir).filePath(QStringLiteral("image_mask_") +
         sanitizedDatasetIdForFilename(dataset_id) + QStringLiteral(".png"));
}

/// Default fused dense PCD path beside the session file (matches post-fusion export naming).
QString defaultFusedCloudPathInSession(const QString& session_dir, const std::string& dataset_id,
                                       bool inspection) {
  const QString prefix =
      inspection ? QStringLiteral("fused_inspection_") : QStringLiteral("fused_");
  const QString id =
      dataset_id.empty() ? QStringLiteral("dataset") : QString::fromStdString(dataset_id);
  return QDir(session_dir).filePath(prefix + id + QStringLiteral(".pcd"));
}

/// Resolve an on-disk image mask for a dataset (session folder, then stored path).
/// Resolve an on-disk global lidar mask PNG (session folder, then stored path).
QString resolveGlobalMaskFilePath(const QString& session_dir, const clc::GlobalMaskMeta& meta) {
  if (meta.path.empty()) {
    const QString by_default = QDir(session_dir).filePath(QStringLiteral("global_mask.png"));
    return QFileInfo::exists(by_default) ? QFileInfo(by_default).absoluteFilePath() : QString();
  }
  const QString stored = QFileInfo(QString::fromStdString(meta.path)).absoluteFilePath();
  if (QFileInfo::exists(stored)) {
    return stored;
  }
  const QString beside = session_dir + QFileInfo(stored).fileName();
  if (QFileInfo::exists(beside)) {
    return QFileInfo(beside).absoluteFilePath();
  }
  return {};
}

QString resolveImageMaskFilePath(const QString& session_dir, const clc::DatasetEntry& ds) {
  const QString by_id = defaultImageMaskPathInSession(session_dir, ds.id);
  if (ds.image_mask.path.empty()) {
    return {};
  }
  const QString stored = QFileInfo(QString::fromStdString(ds.image_mask.path)).absoluteFilePath();
  if (QFileInfo::exists(stored)) {
    return stored;
  }
  const QString beside = QDir(session_dir).filePath(QFileInfo(stored).fileName());
  if (QFileInfo::exists(beside)) {
    return QFileInfo(beside).absoluteFilePath();
  }
  if (QFileInfo::exists(by_id)) {
    return QFileInfo(by_id).absoluteFilePath();
  }
  return {};
}

}  // namespace

void AppController::ensureImageMaskStorage() {
  const auto& datasets = session_.calibration_datasets;
  if (datasets.empty()) return;
  for (auto& dataset : session_.calibration_datasets) {
    image_mask_pixels_by_dataset_.try_emplace(dataset.id);
    image_mask_ops_by_dataset_.try_emplace(dataset.id);
  }
  for (auto it = image_mask_pixels_by_dataset_.begin(); it != image_mask_pixels_by_dataset_.end();) {
    const bool present = std::any_of(datasets.begin(), datasets.end(), [&](const auto& ds) { return ds.id == it->first; });
    if (!present) {
      image_mask_ops_by_dataset_.erase(it->first);
      it = image_mask_pixels_by_dataset_.erase(it);
    } else ++it;
  }
}

void AppController::copyImageMaskToUninitializedDatasets() {
  if (session_.calibration_datasets.empty()) return;
  const auto& source = activeDatasetEntry();
  const auto pixels = image_mask_pixels_by_dataset_[source.id];
  if (pixels.empty()) return;
  const auto source_index = active_calibration_dataset_index_;
  int source_width = 0;
  int source_height = 0;
  if (!imageDimensionsForDataset(source_index, source_width, source_height) ||
      source.image_mask.width != source_width || source.image_mask.height != source_height ||
      pixels.size() != static_cast<std::size_t>(source_width) * source_height) return;
  for (int i = 0; i < static_cast<int>(session_.calibration_datasets.size()); ++i) {
    auto& ds = session_.calibration_datasets[static_cast<std::size_t>(i)];
    if (ds.id == source.id || !image_mask_pixels_by_dataset_[ds.id].empty() || !ds.image_mask.path.empty()) continue;
    int width = 0;
    int height = 0;
    if (!imageDimensionsForDataset(i, width, height) || width != source_width || height != source_height) continue;
    image_mask_pixels_by_dataset_[ds.id] = pixels;
    ds.image_mask = source.image_mask;
    ds.image_mask.path.clear();
  }
}

bool AppController::imageDimensionsForDataset(int dataset_index, int& width,
                                              int& height) const {
  width = 0;
  height = 0;
  if (dataset_index < 0 ||
      dataset_index >= static_cast<int>(session_.calibration_datasets.size())) {
    return false;
  }
  const auto& ds =
      session_.calibration_datasets[static_cast<std::size_t>(dataset_index)];
  if (ds.image_path.empty()) {
    return false;
  }
  const QImage img(QString::fromStdString(ds.image_path));
  if (img.isNull()) {
    return false;
  }
  width = img.width();
  height = img.height();
  return width > 0 && height > 0;
}

bool AppController::imageMaskRasterSizeForDataset(int dataset_index, int& width,
                                                  int& height) const {
  if (main_work_tab_ == 3) {
    const QImage image(imagePath());
    width = image.width(); height = image.height();
    return !image.isNull();
  }
  return imageDimensionsForDataset(dataset_index, width, height);
}

void AppController::reloadImageMaskForDataset(int dataset_index) {
  if (dataset_index < 0 || dataset_index >= static_cast<int>(session_.calibration_datasets.size())) return;
  auto& ds = session_.calibration_datasets[static_cast<std::size_t>(dataset_index)];
  auto& pixels = image_mask_pixels_by_dataset_[ds.id];
  pixels.clear();
  image_mask_ops_by_dataset_[ds.id].clear();
  auto& meta = ds.image_mask;
  if (meta.path.empty() && !session_.image_mask.path.empty()) meta = session_.image_mask;
  if (meta.path.empty()) return;
  int w = meta.width, h = meta.height;
  if ((w <= 0 || h <= 0) && !imageDimensionsForDataset(dataset_index, w, h)) return;
  QString path = resolveImageMaskFilePath(session_directory_, ds);
  if (path.isEmpty()) path = QString::fromStdString(meta.path);
  const QString beside = QDir(session_directory_).filePath(QFileInfo(path).fileName());
  if (!QFileInfo::exists(path) && QFileInfo::exists(beside)) path = beside;
  std::string error;
  if (!clc::load_mask_png(path.toStdString(), w, h, pixels, error)) {
    qCWarning(lcClcDataset).noquote() << QStringLiteral("image mask reload failed: %1").arg(QString::fromStdString(error));
    return;
  }
  meta.path = QFileInfo(path).absoluteFilePath().toStdString();
  meta.width = w;
  meta.height = h;
}

void AppController::persistCalibrationImageMasksToSessionDir(const QString& dir) {
  ensureImageMaskStorage();
  for (auto& ds : session_.calibration_datasets) {
    const auto& pixels = image_mask_pixels_by_dataset_[ds.id];
    if (pixels.empty()) continue;
    const QString path = defaultImageMaskPathInSession(dir, ds.id);
    if (clc::save_mask_png(path.toStdString(), ds.image_mask.width, ds.image_mask.height, pixels)) {
      ds.image_mask.path = QFileInfo(path).absoluteFilePath().toStdString();
    } else {
      qCWarning(lcClcDataset) << "failed to write image mask for" << QString::fromStdString(ds.id);
    }
  }
  session_.image_mask = {};
}

void AppController::persistFusedCloudsToSessionDir(const QString& dir) {
  stashActiveCalibrationFusedCloudInMemoryCache();

  const auto cloud_for_calibration_dataset =
      [this](int dataset_index, glim_cloud_fusion::DensePointCloud& out) -> bool {
        const auto cached = calibration_fused_cloud_memory_cache_.find(dataset_index);
        if (cached != calibration_fused_cloud_memory_cache_.end() &&
            !cached->second.points.empty()) {
          out = cached->second;
          return true;
        }
        if (fused_cloud_dataset_index_.has_value() &&
            *fused_cloud_dataset_index_ == dataset_index && !fused_cloud_is_inspection_ &&
            !fused_cloud_.points.empty()) {
          out = fused_cloud_;
          return true;
        }
        return false;
      };

  const auto cloud_for_inspection_dataset =
      [this](int dataset_index, glim_cloud_fusion::DensePointCloud& out) -> bool {
        if (fused_cloud_dataset_index_.has_value() &&
            *fused_cloud_dataset_index_ == dataset_index && fused_cloud_is_inspection_ &&
            !fused_cloud_.points.empty()) {
          out = fused_cloud_;
          return true;
        }
        const auto cached = inspection_fused_cloud_memory_cache_.find(dataset_index);
        if (cached != inspection_fused_cloud_memory_cache_.end() && !cached->second.points.empty()) {
          out = cached->second;
          return true;
        }
        return false;
      };

  const auto persist_dataset = [&](clc::DatasetEntry& ds, int dataset_index, bool inspection) {
    if (!inspection && !ds.recording_id.empty()) return;
    if (!inspection && clc::calibration_dataset_is_placeholder(ds)) {
      return;
    }
    clc::sync_calibration_dataset_identity(ds);
    const QString target_path =
        defaultFusedCloudPathInSession(dir, ds.id, inspection);
    const QString target_abs = QFileInfo(target_path).absoluteFilePath();

    glim_cloud_fusion::DensePointCloud cloud;
    const bool has_memory_cloud =
        inspection ? cloud_for_inspection_dataset(dataset_index, cloud)
                   : cloud_for_calibration_dataset(dataset_index, cloud);

    if (has_memory_cloud) {
      std::string save_err;
      if (!clc::save_dense_pcd(target_abs.toStdString(), cloud, save_err)) {
        qCWarning(lcClcDataset).noquote()
            << QStringLiteral("failed to write fused cloud for dataset id=%1: %2")
                   .arg(QString::fromStdString(ds.id))
                   .arg(QString::fromStdString(save_err));
        return;
      }
      ds.fused_cloud_path = target_abs.toStdString();
      ds.fusion_complete = true;
      clc::sync_dataset_fusion_status(ds);
      return;
    }

    if (QFileInfo::exists(target_abs)) {
      ds.fused_cloud_path = target_abs.toStdString();
      ds.fusion_complete = true;
      clc::sync_dataset_fusion_status(ds);
      return;
    }

    if (!ds.fused_cloud_path.empty()) {
      const QString stored = QFileInfo(QString::fromStdString(ds.fused_cloud_path)).absoluteFilePath();
      if (QFileInfo::exists(stored)) {
        if (stored != target_abs) {
          std::string load_err;
          if (!clc::load_fused_dense_pcd(stored.toStdString(), cloud, load_err)) {
            qCWarning(lcClcDataset).noquote()
                << QStringLiteral("fused cloud copy skipped (load failed) id=%1: %2")
                       .arg(QString::fromStdString(ds.id))
                       .arg(QString::fromStdString(load_err));
            return;
          }
          std::string save_err;
          if (!clc::save_dense_pcd(target_abs.toStdString(), cloud, save_err)) {
            qCWarning(lcClcDataset).noquote()
                << QStringLiteral("failed to copy fused cloud into session dir id=%1: %2")
                       .arg(QString::fromStdString(ds.id))
                       .arg(QString::fromStdString(save_err));
            return;
          }
        }
        ds.fused_cloud_path = target_abs.toStdString();
        clc::sync_dataset_fusion_status(ds);
      }
    }
  };

  for (int i = 0; i < static_cast<int>(session_.calibration_datasets.size()); ++i) {
    persist_dataset(session_.calibration_datasets[static_cast<std::size_t>(i)], i, false);
  }
  for (int i = 0; i < static_cast<int>(session_.inspection_datasets.size()); ++i) {
    persist_dataset(session_.inspection_datasets[static_cast<std::size_t>(i)], i, true);
  }
}

QString AppController::imageMaskPath() const {
  return QString::fromStdString(activeDatasetEntry().image_mask.path);
}

bool AppController::imageMaskActive() const {
  const auto it = image_mask_pixels_by_dataset_.find(activeDatasetEntry().id);
  if (it == image_mask_pixels_by_dataset_.end()) return false;
  return std::any_of(it->second.begin(), it->second.end(), [](std::uint8_t v) { return v != 255; });
}

int AppController::imageMaskRasterWidth() const {
  int w = 0;
  int h = 0;
  if (!imageMaskRasterSizeForDataset(active_calibration_dataset_index_, w, h)) {
    return 0;
  }
  return w;
}

int AppController::imageMaskRasterHeight() const {
  int w = 0;
  int h = 0;
  if (!imageMaskRasterSizeForDataset(active_calibration_dataset_index_, w, h)) {
    return 0;
  }
  return h;
}

int AppController::imageMaskWidth() const { return imageMaskRasterWidth(); }

int AppController::imageMaskHeight() const { return imageMaskRasterHeight(); }

QByteArray AppController::imageMaskPreview() const {
  const int w = imageMaskRasterWidth();
  const int h = imageMaskRasterHeight();
  if (w <= 0 || h <= 0) {
    return {};
  }
  const std::size_t n = static_cast<std::size_t>(w * h);
  std::vector<std::uint8_t> preview;
  const auto& ds = activeDatasetEntry();
  const auto it = image_mask_pixels_by_dataset_.find(ds.id);
  if (it != image_mask_pixels_by_dataset_.end() && ds.image_mask.width == w &&
      ds.image_mask.height == h && it->second.size() == n) {
    preview = it->second;
  }
  if (preview.empty()) {
    preview.assign(n, 255);
  }
  QByteArray out;
  out.resize(static_cast<int>(preview.size()));
  std::memcpy(out.data(), preview.data(), preview.size());
  return out;
}

void AppController::setImageMaskPolygonPending(bool pending) {
  if (image_mask_polygon_pending_ == pending) {
    return;
  }
  image_mask_polygon_pending_ = pending;
  emit imageMaskPolygonPendingChanged();
  emit imageMaskChanged();
}

void AppController::rebuildImageMaskFromOps(int dataset_index) {
  ensureImageMaskStorage();
  int w = 0, h = 0;
  if (!imageMaskRasterSizeForDataset(dataset_index, w, h)) return;
  auto& ops = image_mask_ops_by_dataset_[activeDatasetEntry().id];
  auto& pixels = image_mask_pixels_by_dataset_[activeDatasetEntry().id];
  if (ops.empty()) return;
  if (!pixels.empty() && (activeDatasetEntry().image_mask.width != w || activeDatasetEntry().image_mask.height != h)) {
    setStatus(QStringLiteral("Image dimensions do not match the dataset image mask"));
    ops.clear();
    return;
  }
  if (pixels.empty()) pixels.assign(static_cast<std::size_t>(w) * h, 255);
  const auto& op = ops.back();
  const auto inside = clc::rasterize_mask(w, h, {op.polygon}, true);
  for (std::size_t i = 0; i < pixels.size(); ++i) {
    if (inside[i] != 0) pixels[i] = op.keep_inside ? 255 : 0;
  }
  ops.clear();
  activeDatasetEntry().image_mask.width = w;
  activeDatasetEntry().image_mask.height = h;
  activeDatasetEntry().image_mask.path.clear();
  emit imageMaskChanged();
}

void AppController::commitImageMaskPolygonNative(const std::vector<QPointF>& nativeVertices) {
  if (nativeVertices.size() < 3) {
    return;
  }
  pending_image_mask_polygon_ = {};
  for (const QPointF& p : nativeVertices) {
    pending_image_mask_polygon_.vertices.emplace_back(static_cast<float>(p.x()),
                                                      static_cast<float>(p.y()));
  }
  setImageMaskPolygonPending(true);
  setStatus(QStringLiteral("Image mask polygon closed — choose Keep or Remove"));
}

std::vector<QPointF> AppController::pendingImageMaskPolygonNativePoints() const {
  if (!image_mask_polygon_pending_) {
    return {};
  }
  std::vector<QPointF> out;
  for (const auto& v : pending_image_mask_polygon_.vertices) {
    out.emplace_back(v.x, v.y);
  }
  return out;
}

void AppController::applyPendingImageMaskKeep() {
  if (!image_mask_polygon_pending_) {
    return;
  }
  if (!image_mask_pixels_by_dataset_.empty() && !image_mask_pixels_by_dataset_[activeDatasetEntry().id].empty() &&
      (activeDatasetEntry().image_mask.width != imageMaskRasterWidth() || activeDatasetEntry().image_mask.height != imageMaskRasterHeight())) {
    setStatus(QStringLiteral("Image dimensions do not match the dataset image mask"));
    return;
  }
  ensureImageMaskStorage();
  auto& ops = image_mask_ops_by_dataset_[activeDatasetEntry().id];
  ops.push_back({pending_image_mask_polygon_, true});
  pending_image_mask_polygon_ = {};
  setImageMaskPolygonPending(false);
  rebuildImageMaskFromOps(active_calibration_dataset_index_);
  setStatus(QStringLiteral("Image mask updated (keep region)"));
}

void AppController::applyPendingImageMaskRemove() {
  if (!image_mask_polygon_pending_) {
    return;
  }
  if (!image_mask_pixels_by_dataset_.empty() && !image_mask_pixels_by_dataset_[activeDatasetEntry().id].empty() &&
      (activeDatasetEntry().image_mask.width != imageMaskRasterWidth() || activeDatasetEntry().image_mask.height != imageMaskRasterHeight())) {
    setStatus(QStringLiteral("Image dimensions do not match the dataset image mask"));
    return;
  }
  ensureImageMaskStorage();
  auto& ops = image_mask_ops_by_dataset_[activeDatasetEntry().id];
  ops.push_back({pending_image_mask_polygon_, false});
  pending_image_mask_polygon_ = {};
  setImageMaskPolygonPending(false);
  rebuildImageMaskFromOps(active_calibration_dataset_index_);
  setStatus(QStringLiteral("Image mask updated (remove region)"));
}

void AppController::discardPendingImageMaskPolygon() {
  if (!image_mask_polygon_pending_) {
    return;
  }
  pending_image_mask_polygon_ = {};
  setImageMaskPolygonPending(false);
  emit imageMaskChanged();
  setStatus(QStringLiteral("Pending image mask polygon discarded"));
}

void AppController::confirmImageMask() {
  if (image_mask_polygon_pending_) {
    setStatus(QStringLiteral("Finish or discard the pending polygon before confirming the image mask"));
    return;
  }
  copyImageMaskToUninitializedDatasets();
  setImageMaskEditorOpen(false);
  setStatus(QStringLiteral("Image mask confirmed for matching unmasked datasets"));
}

void AppController::clearImageMask() {
  ensureImageMaskStorage();
  const auto& idx = activeDatasetEntry().id;
  image_mask_ops_by_dataset_[idx].clear();
  image_mask_pixels_by_dataset_[idx].clear();
  pending_image_mask_polygon_ = {};
  setImageMaskPolygonPending(false);
  activeDatasetEntry().image_mask = {};
  emit imageMaskChanged();
  setStatus(QStringLiteral("Image optimization mask cleared"));
}

bool AppController::saveImageMask() {
  ensureImageMaskStorage();
  const int w = imageMaskRasterWidth();
  const int h = imageMaskRasterHeight();
  const auto& idx = activeDatasetEntry().id;
  const auto& pixels = image_mask_pixels_by_dataset_[idx];
  if (w <= 0 || h <= 0 || pixels.size() != static_cast<std::size_t>(w * h)) {
    setStatus(QStringLiteral("No image mask to save (draw polygons or load a mask first)"));
    return false;
  }
  QString dir = session_directory_;
  if (dir.isEmpty()) {
    dir = QFileDialog::getExistingDirectory(nullptr, QStringLiteral("Save image mask to session folder"));
    if (dir.isEmpty()) {
      return false;
    }
    setSessionDirectory(dir);
  }
  const QString path =
    QDir(dir).filePath(QFileInfo(defaultImageMaskPathInSession(dir, activeDatasetEntry().id)).fileName());
  if (!clc::save_mask_png(path.toStdString(), w, h, pixels)) {
    setStatus(QStringLiteral("Failed to write image mask"));
    return false;
  }
  activeDatasetEntry().image_mask.path = path.toStdString();
  activeDatasetEntry().image_mask.width = w;
  activeDatasetEntry().image_mask.height = h;
  emit imageMaskChanged();
  setStatus(QStringLiteral("Image mask saved to %1").arg(path));
  return true;
}

bool AppController::loadImageMask() {
  const int w = imageMaskRasterWidth();
  const int h = imageMaskRasterHeight();
  if (w <= 0 || h <= 0) {
    setStatus(QStringLiteral("Load a calibration image before loading an image mask"));
    return false;
  }
  QString path = imageMaskPath();
  if (path.isEmpty()) {
    path = browseImageMaskFile();
    return !path.isEmpty();
  }
  ensureImageMaskStorage();
  std::string error;
  auto& pixels = image_mask_pixels_by_dataset_[activeDatasetEntry().id];
  if (!clc::load_mask_png(path.toStdString(), w, h, pixels, error)) {
    setStatus(QString::fromStdString(error));
    return false;
  }
  image_mask_ops_by_dataset_[activeDatasetEntry().id].clear();
  setImageMaskPolygonPending(false);
  activeDatasetEntry().image_mask.path = path.toStdString();
  activeDatasetEntry().image_mask.width = w;
  activeDatasetEntry().image_mask.height = h;
  emit imageMaskChanged();
  setStatus(QStringLiteral("Image mask loaded"));
  return true;
}

QString AppController::browseImageMaskFile() {
  const QString file = QFileDialog::getOpenFileName(
    nullptr,
    QStringLiteral("Load image mask PNG"),
    session_directory_,
    QStringLiteral("PNG mask (*.png)"));
  if (file.isEmpty()) {
    return QString();
  }
  const int w = imageMaskRasterWidth();
  const int h = imageMaskRasterHeight();
  if (w <= 0 || h <= 0) {
    setStatus(QStringLiteral("Load a calibration image before loading an image mask"));
    return QString();
  }
  ensureImageMaskStorage();
  std::string error;
  auto& pixels = image_mask_pixels_by_dataset_[activeDatasetEntry().id];
  if (!clc::load_mask_png(file.toStdString(), w, h, pixels, error)) {
    setStatus(QString::fromStdString(error));
    return QString();
  }
  image_mask_ops_by_dataset_[activeDatasetEntry().id].clear();
  setImageMaskPolygonPending(false);
  activeDatasetEntry().image_mask.path = file.toStdString();
  activeDatasetEntry().image_mask.width = w;
  activeDatasetEntry().image_mask.height = h;
  emit imageMaskChanged();
  setStatus(QStringLiteral("Image mask loaded"));
  return file;
}

void AppController::setImageMaskEditorOpen(bool open) {
  if (image_mask_editor_open_ == open) {
    return;
  }
  image_mask_editor_open_ = open;
  if (open) {
    refreshCameraPreview();
    emit imageMaskChanged();
  }
  emit imageMaskEditorOpenChanged();
  emit activeDatasetSelectionLockChanged();
}

bool AppController::resolveImageMaskForAlignment(
  int dataset_index,
  const clc::DatasetEntry& ds,
  int image_cols,
  int image_rows,
  std::vector<std::uint8_t>& mask_out,
  std::string& error) {
  mask_out.clear();
  error.clear();
  Q_UNUSED(dataset_index);
  const std::size_t expected =
    static_cast<std::size_t>(image_cols) * static_cast<std::size_t>(image_rows);
  if (expected == 0) {
    return true;
  }
  ensureImageMaskStorage();
  const auto& pixels = image_mask_pixels_by_dataset_[ds.id];
  if (pixels.empty()) {
    if (!ds.image_mask.path.empty()) {
      error = "dataset image mask could not be loaded: " + ds.image_mask.path;
      return false;
    }
    return true;
  }
  if (ds.image_mask.width != image_cols || ds.image_mask.height != image_rows || pixels.size() != expected) {
    error = "image dimensions do not match the dataset image mask";
    return false;
  }
  mask_out = pixels;
  return true;
}

/// Load First Readable Scan from disk or session.
bool AppController::loadFirstReadableScan(clc::PointXYZITCloud &cloud,
                                          std::string &err) {
  if (main_work_tab_ == 3) {
    session_.ensurePrimaryInspection();
  }
  const auto &dataset = activeDatasetEntry();
  if (dataset.pcd_paths.empty()) {
    err = "no PCD files in catalog";
    return false;
  }
  if (main_work_tab_ == 3 && mask_editor_open_) {
    const int index = std::clamp(mask_preview_scan_index_, 0, static_cast<int>(dataset.pcd_paths.size()) - 1);
    return clc::load_pcd_xyzit(dataset.pcd_paths[static_cast<std::size_t>(index)], cloud, err, dataset.pcd_paths.size() > 1);
  }
  if (!dataset.recording_id.empty()) {
    clc::ScanAssociation association;
    const auto mode = dataset.interpolate_pose ? clc::PoseAssociationMode::Interpolate : clc::PoseAssociationMode::ClosestScan;
    if (!clc::associate_image_with_scans(dataset.image_path, dataset.pcd_paths, mode, association, err)) return false;
    const auto index = association.image_stamp - association.before_stamp <= association.after_stamp - association.image_stamp
                           ? association.before : association.after;
    return clc::load_pcd_xyzit(dataset.pcd_paths[index], cloud, err, true);
  }
  const bool check_filename_stamp = dataset.pcd_paths.size() > 1;
  for (const auto& path : dataset.pcd_paths) {
    if (clc::load_pcd_xyzit(path, cloud, err, check_filename_stamp)) return true;
  }
  if (err.empty()) {
    err = "no readable PCD in catalog";
  }
  return false;
}

/// Load the first readable PCD from a calibration dataset catalog.
bool AppController::loadFirstReadableScanForDataset(
    int calibration_dataset_index, clc::PointXYZITCloud &cloud,
    std::string &err) {
  if (calibration_dataset_index < 0 ||
      calibration_dataset_index >=
          static_cast<int>(session_.calibration_datasets.size())) {
    err = "invalid calibration dataset index";
    return false;
  }
  const auto &dataset =
      session_.calibration_datasets[static_cast<std::size_t>(
          calibration_dataset_index)];
  if (dataset.pcd_paths.empty()) {
    err = "no PCD files in catalog";
    return false;
  }
  if (mask_editor_open_) {
    const int index = std::clamp(mask_preview_scan_index_, 0, static_cast<int>(dataset.pcd_paths.size()) - 1);
    return clc::load_pcd_xyzit(dataset.pcd_paths[static_cast<std::size_t>(index)], cloud, err, dataset.pcd_paths.size() > 1);
  }
  for (const auto& path : dataset.pcd_paths) {
    if (clc::load_pcd_xyzit(path, cloud, err, dataset.pcd_paths.size() > 1)) return true;
  }
  if (err.empty()) {
    err = "no readable PCD in catalog";
  }
  return false;
}

/// Recompute and push Range Image to the UI or viewer.
void AppController::refreshRangeImage() {
  if (main_work_tab_ == 3) {
    clc::PointXYZITCloud cloud;
    std::string error;
    if (!fusion_blocked_ && loadFirstReadableScan(cloud, error)) {
      range_image_ = clc::build_range_image(cloud);
      refreshRangeImageDisplay();
    } else {
      range_image_ = {};
      range_image_display_ = {};
    }
    emit maskChanged();
    emit rangeImageChanged();
    return;
  }
  if (session_.calibration_datasets.empty()) {
    refreshRangeImageForDataset(-1);
    return;
  }
  int index = active_calibration_dataset_index_;
  if (mask_editor_open_) {
    index = mask_preview_dataset_index_;
  }
  refreshRangeImageForDataset(index);
}

/// Build range_image_ from the first scan of the given calibration dataset.
void AppController::refreshRangeImageForDataset(int calibration_dataset_index) {
  const int previous_width = range_image_.width;
  const int previous_height = range_image_.height;
  range_image_ = {};
  range_image_display_ = {};
  if (calibration_dataset_index < 0 ||
      calibration_dataset_index >=
          static_cast<int>(session_.calibration_datasets.size()) ||
      fusion_blocked_) {
    emit rangeImageChanged();
    return;
  }
  const auto &dataset =
      session_.calibration_datasets[static_cast<std::size_t>(
          calibration_dataset_index)];
  if (dataset.pcd_paths.empty()) {
    emit rangeImageChanged();
    return;
  }
  clc::PointXYZITCloud cloud;
  std::string err;
  if (!loadFirstReadableScanForDataset(calibration_dataset_index, cloud, err)) {
    setStatus(QString::fromStdString(err));
    emit rangeImageChanged();
    return;
  }
  range_image_ = clc::build_range_image(cloud);
  emit maskChanged();
  if (previous_width > 0 && previous_height > 0 &&
      (range_image_.width != previous_width ||
       range_image_.height != previous_height)) {
    discardPendingMaskPolygon();
  }
  const auto channel = range_channel_ == 0 ? clc::RangeImageChannel::Range
                                           : clc::RangeImageChannel::Intensity;
  const std::vector<float> &values = channel == clc::RangeImageChannel::Range
                                         ? range_image_.range
                                         : range_image_.intensity;
  if (!values.empty()) {
    if (channel == clc::RangeImageChannel::Range) {
      range_data_min_ =
          static_cast<double>(clc::range_colormap_data_min(range_image_.range));
      range_data_max_ =
          static_cast<double>(clc::range_colormap_data_max(range_image_.range));
    } else {
      const auto [min_it, max_it] =
          std::minmax_element(values.begin(), values.end());
      range_data_min_ = static_cast<double>(*min_it);
      range_data_max_ = static_cast<double>(autoMaxValue(values));
    }
  }
  if (range_colormap_max_ <= range_colormap_min_) {
    range_colormap_min_ = range_data_min_;
    range_colormap_max_ = range_data_max_;
  }
  refreshRangeImageDisplay();
  emit rangeImageChanged();
}

/// Recompute and push Range Image Display to the UI or viewer.
void AppController::refreshRangeImageDisplay() {
  if (range_image_.width <= 0 || range_image_.height <= 0) {
    range_image_display_ = {};
    emit rangeImageChanged();
    return;
  }
  const auto channel = range_channel_ == 0 ? clc::RangeImageChannel::Range
                                           : clc::RangeImageChannel::Intensity;
  range_image_display_ = rangeImageToDisplay(
      range_image_, channel, static_cast<float>(range_colormap_min_),
      static_cast<float>(range_colormap_max_), range_y_stretch_);
  emit rangeImageChanged();
}

/// AppController::applySessionToViewer implementation.
void AppController::applySessionToViewer() {
  auto *item = qobject_cast<psiviz::PointCloudItem *>(viewer_);
  if (!item) {
    return;
  }
  item->setPoseMatrix(mat4dToPoseMatrix(clc::multiply(viewer_world_from_lidar_, clc::inverseRigid(session_.T_camera_lidar))));
  item->setLidarPoseMatrix(mat4dToPoseMatrix(viewer_world_from_lidar_));
  item->setCameraAxisLength(1.0);
}

/// Recompute and push Viewer Gizmo State to the UI or viewer.
void AppController::refreshViewerAnnotationState() {
  auto *item = qobject_cast<psiviz::PointCloudItem *>(viewer_);
  if (!item) {
    return;
  }
  const bool align_tab = main_work_tab_ == 1 || main_work_tab_ == 2;
  const bool datasets_tab = main_work_tab_ == 0;
  const bool has_cloud = item->hasPointCloudContent();
  const bool dataset_loaded = !session_.calibration_datasets.empty() &&
                              active_calibration_dataset_index_ >= 0;
  const bool linked = usesLinkedProjection();
  const bool show_lidar_triad =
      main_work_tab_ != 3 && has_cloud && dataset_loaded &&
      (!linked || viewer_recording_pose_valid_);
  const bool has_extrinsic = clc::session_extrinsic_available(session_);
  const bool show_camera_triad = show_lidar_triad && has_extrinsic;

  item->setSceneOverlayTriads(show_camera_triad, show_lidar_triad);
  item->setGizmoEnabled(has_cloud);
  item->setGizmoManipulable(false);
  item->setPickingEnabled(pickingAllowed() && main_work_tab_ == 1);

  bool frustum_valid = false;
  double fx = 0.;
  double fy = 0.;
  double cx = 0.;
  double cy = 0.;
  double img_w = 0.;
  double img_h = 0.;
  const bool show_frustum = has_extrinsic && (align_tab || datasets_tab) && has_cloud &&
                            dataset_loaded && session_.camera.intrinsics.size() >= 4;
  if (!linked && show_frustum && !projection_image_.empty()) {
    fx = session_.camera.intrinsics[0];
    fy = session_.camera.intrinsics[1];
    cx = session_.camera.intrinsics[2];
    cy = session_.camera.intrinsics[3];
    img_w = static_cast<double>(projection_image_.cols);
    img_h = static_cast<double>(projection_image_.rows);
    frustum_valid = fx > 0. && fy > 0. && img_w > 0. && img_h > 0.;
  }
  constexpr float frustum_depth_m = 2.f;
  item->setCameraFrustumIntrinsics(frustum_valid, fx, fy, cx, cy, img_w, img_h, frustum_depth_m);

  std::vector<psiviz::PosedCameraFrustum> frustums;
  if (linked && show_frustum) {
    const auto& intrinsics = session_.camera.intrinsics;
    const auto& active_id = activeDatasetEntry().id;
    const auto lidar_from_camera = clc::inverseRigid(session_.T_camera_lidar);
    frustums.reserve(linked_frustum_images_.size());
    for (const auto& image : linked_frustum_images_) {
      const psiviz::CameraFrustumParams params{
          intrinsics[0] > 0. && intrinsics[1] > 0.,
          static_cast<float>(intrinsics[0]), static_cast<float>(intrinsics[1]),
          static_cast<float>(intrinsics[2]), static_cast<float>(intrinsics[3]),
          static_cast<float>(image.image_size.width()), static_cast<float>(image.image_size.height()),
          frustum_depth_m};
      frustums.push_back({params, mat4dToMat4f(clc::multiply(image.cloud_from_lidar, lidar_from_camera)),
                          image.dataset_id == active_id});
    }
  }
  item->setCameraFrustums(std::move(frustums));
}

/// Show the first readable scan when the active dataset has no fused cloud yet.
void AppController::uploadActiveDatasetPreviewScanToViewer() {
  if (fusion_blocked_) {
    setPointCount(0);
    clearViewerPointCloud();
    refreshViewerAnnotationState();
    return;
  }
  auto &ds = activeDatasetEntry();
  if (ds.pcd_paths.empty()) {
    repopulateActiveDatasetPcdCatalogIfEmpty();
  }
  if (ds.pcd_paths.empty()) {
    setPointCount(0);
    clearViewerPointCloud();
    refreshViewerAnnotationState();
    return;
  }
  uploadPreviewScanToViewer();
  refreshViewerAnnotationState();
  syncCorrespondenceMarkers();
}

/// Load Active Dataset Cloud To Viewer from disk or session.
void AppController::loadActiveDatasetCloudToViewer() {
  if (main_work_tab_ != 3 && session_.calibration_datasets.empty()) {
    setPointCount(0);
    clearViewerPointCloud();
    refreshViewerAnnotationState();
    return;
  }
  if (main_work_tab_ == 3) {
    viewer_recording_id_.clear();
    viewer_world_from_lidar_ = clc::Mat4d::identity();
    session_.ensurePrimaryInspection();
    auto &ds = activeDatasetEntry();
    if (fusedCloudBelongsToActiveContext() && !fused_cloud_.points.empty()) {
      uploadFusedCloudToViewer();
      refreshViewerAnnotationState();
      return;
    }
    if (!ds.fused_cloud_path.empty()) {
      glim_cloud_fusion::DensePointCloud dense;
      std::string err;
      if (clc::load_fused_dense_pcd(ds.fused_cloud_path, dense, err)) {
        fused_cloud_ = dense;
        fused_cloud_dataset_index_ = active_inspection_dataset_index_;
        fused_cloud_is_inspection_ = true;
        setPointCount(static_cast<int>(dense.points.size()));
        uploadFusedCloudToViewer();
        refreshViewerAnnotationState();
        return;
      }
      onFusedCloudDiskLoadFailed(
          ds, QString::fromStdString(ds.fused_cloud_path));
    }
    const auto cached = inspection_fused_cloud_memory_cache_.find(active_inspection_dataset_index_);
    if (cached != inspection_fused_cloud_memory_cache_.end() && !cached->second.points.empty()) {
      fused_cloud_ = cached->second;
      fused_cloud_dataset_index_ = active_inspection_dataset_index_;
      fused_cloud_is_inspection_ = true;
      setPointCount(static_cast<int>(fused_cloud_.points.size()));
      uploadFusedCloudToViewer();
      reprojectViewerCameraRgb();
      return;
    }
    uploadActiveDatasetPreviewScanToViewer();
    return;
  }
  auto &ds = activeDatasetEntry();
  if (!ds.recording_id.empty()) {
    const auto* recording = recordingForDataset(ds);
    if (!recording || !recording->fusion_complete) {
      viewer_recording_id_.clear();
      viewer_world_from_lidar_ = clc::Mat4d::identity();
      uploadActiveDatasetPreviewScanToViewer();
      return;
    }
    clc::Mat4d world_from_lidar;
    std::string error;
    const bool pose_valid = recordingDatasetPose(ds, world_from_lidar, error);
    if (!pose_valid) setStatus(QStringLiteral("%1: %2").arg(QString::fromStdString(ds.id), QString::fromStdString(error)));
    auto& cloud = recording_cloud_cache_[recording->id];
    if (!cloud) {
      cloud = std::make_shared<glim_cloud_fusion::DensePointCloud>();
      if (!clc::load_fused_dense_pcd(recording->fused_cloud_path, *cloud, error)) {
        recording_cloud_cache_.erase(recording->id);
        clearViewerPointCloud();
        clearFusedCloudCache();
        setStatus(QString::fromStdString(error));
        return;
      }
    }
    if (cloud->points.empty()) {
      clearViewerPointCloud();
      clearFusedCloudCache();
      setStatus(QStringLiteral("The fused recording cloud is empty"));
      return;
    }
    const bool same_recording_cloud = viewer_recording_id_ == recording->id &&
        fusedCloudBelongsToActiveContext() && viewer_recording_cloud_.lock() == cloud;
    if (!same_recording_cloud) {
      linked_frustum_images_.clear();
      fused_cloud_ = *cloud;
      viewer_recording_cloud_ = cloud;
    }
    viewer_recording_id_ = recording->id;
    viewer_recording_pose_valid_ = pose_valid;
    viewer_world_from_lidar_ = pose_valid ? world_from_lidar : clc::Mat4d::identity();
    fused_cloud_dataset_index_ = active_calibration_dataset_index_;
    fused_cloud_is_inspection_ = false;
    setPointCount(static_cast<int>(fused_cloud_.points.size()));
    if (same_recording_cloud) {
      refreshLinkedImageFiles();
    } else {
      uploadFusedCloudToViewer();
    }
    applySessionToViewer();
    refreshViewerAnnotationState();
    return;
  }
  viewer_recording_id_.clear();
  viewer_world_from_lidar_ = clc::Mat4d::identity();
  if (fusedCloudBelongsToActiveContext() && !fused_cloud_.points.empty()) {
    uploadFusedCloudToViewer();
    reprojectViewerCameraRgb();
    refreshViewerAnnotationState();
    return;
  }
  if (!ds.fused_cloud_path.empty()) {
    glim_cloud_fusion::DensePointCloud dense;
    std::string err;
    if (clc::load_fused_dense_pcd(ds.fused_cloud_path, dense, err)) {
      fused_cloud_ = dense;
      fused_cloud_dataset_index_ = active_calibration_dataset_index_;
      fused_cloud_is_inspection_ = false;
      calibration_fused_cloud_memory_cache_[active_calibration_dataset_index_] =
          dense;
      setPointCount(static_cast<int>(dense.points.size()));
      uploadFusedCloudToViewer();
      reprojectViewerCameraRgb();
      refreshViewerAnnotationState();
      return;
    }
    onFusedCloudDiskLoadFailed(
        ds, QString::fromStdString(ds.fused_cloud_path));
  }
  if (restoreCalibrationFusedCloudFromMemoryCache(
          active_calibration_dataset_index_)) {
    setPointCount(static_cast<int>(fused_cloud_.points.size()));
    uploadFusedCloudToViewer();
    reprojectViewerCameraRgb();
    refreshViewerAnnotationState();
    return;
  }
  uploadActiveDatasetPreviewScanToViewer();
}

/// AppController::emitSessionUiState implementation.
void AppController::emitSessionUiState() {
  emit scanTimeChanged();
  emit fusionParamsChanged();
  emit calibrationParamsChanged();
  emit sessionPathsChanged();
  emit pcdCatalogChanged();
  emit sessionLoaded();
  applySessionToViewer();
  if (!session_.calibration_datasets.empty() && !fusion_blocked_) {
    refreshRangeImage();
    loadActiveDatasetCloudToViewer();
  }
}

/// Load a session from a directory and refresh all UI state.
bool AppController::loadSession(const QString &directory) {
  if (worker_running_) return false;
  const QString dir = normalizedDirectoryPath(directory);
  if (dir.isEmpty()) {
    setStatus(QStringLiteral("Session directory is empty"));
    return false;
  }
  QString path = dir + QStringLiteral("/session.yaml");
  const QString legacy_path = dir + QStringLiteral("/session.json");
  if (!QFileInfo::exists(path) && QFileInfo::exists(legacy_path)) {
    path = legacy_path;
  }
  clc::SessionData loaded;
  std::string load_error;
  if (!clc::load_session(path.toStdString(), loaded, load_error)) {
    const QString detail =
        load_error.empty() ? QString() : QStringLiteral(": %1").arg(QString::fromStdString(load_error));
    setStatus(QStringLiteral("Failed to load session from %1%2").arg(path, detail));
    qCWarning(lcClcDataset).noquote()
        << QStringLiteral("session load failed (%1): %2")
               .arg(path)
               .arg(QString::fromStdString(load_error));
    clearCalibrationDatasetVisuals();
    return false;
  }
  session_ = std::move(loaded);
  recording_cloud_cache_.clear();
  inspection_fused_cloud_memory_cache_.clear();
  active_inspection_dataset_index_ = std::max(0, std::min(active_inspection_dataset_index_, static_cast<int>(session_.inspection_datasets.size()) - 1));
  clc::prune_placeholder_calibration_datasets(session_);
  invalidateProjectionImageCache();
  clearCalibrationFusedCloudMemoryCache();
  clearFusedCloudCache();
  if (session_.calibration_datasets.empty()) {
    active_calibration_dataset_index_ = 0;
  } else {
    active_calibration_dataset_index_ =
        std::clamp(active_calibration_dataset_index_, 0,
                   static_cast<int>(session_.calibration_datasets.size()) - 1);
  }
  session_.fusion_params.scan_time = session_.scan_time;
  setSessionDirectory(dir);
  if (!session_.calibration_datasets.empty() &&
      !activeDatasetEntry().cloud_directory.empty()) {
    // Keep the saved catalog when present; rescanning would pick up fused_*.pcd exports.
    if (activeDatasetEntry().pcd_paths.empty()) {
      refreshPcdCatalog();
    } else {
      fusion_blocked_ = false;
      emit pcdCatalogChanged();
      emit calibrationDatasetsChanged();
    }
  } else if (!activeDatasetEntry().pcd_paths.empty()) {
    emit pcdCatalogChanged();
  }
  if (!session_.intrinsics_path.empty()) {
    std::string error;
    if (!clc::load_camera_intrinsics_file(session_.intrinsics_path, session_.camera, error)) {
      qCWarning(lcClcDataset).noquote()
          << QStringLiteral("session intrinsics load failed (%1): %2")
                 .arg(QString::fromStdString(session_.intrinsics_path))
                 .arg(QString::fromStdString(error));
    }
  }
  mask_ops_.clear();
  pending_mask_polygon_ = {};
  setMaskPolygonPending(false);
  global_mask_pixels_.clear();
  if (session_.global_mask.width > 0 && session_.global_mask.height > 0) {
    {
      mask_ops_ = session_.global_mask.ops;
      clc::GlobalMaskMeta meta = session_.global_mask;
      const QString resolved = meta.path.empty() && !session_.scan_masks.empty()
                                   ? QString() : resolveGlobalMaskFilePath(dir, meta);
      if (!resolved.isEmpty()) {
        meta.path = resolved.toStdString();
        session_.global_mask.path = meta.path;
      }
      std::string error;
      if ((!meta.path.empty() || !meta.ops.empty()) &&
          !clc::rasterize_global_mask(meta, dir.toStdString(), global_mask_pixels_, error)) {
        fusion_blocked_ = true;
        fusion_block_reason_ = QString::fromStdString(error);
        qCWarning(lcClcDataset).noquote()
            << QStringLiteral("session global mask restore failed: %1")
                   .arg(QString::fromStdString(error));
      }
    }
  }
  refreshCameraPreview();
  setStatus(QStringLiteral("Session loaded"));
  qCInfo(lcClcDataset).noquote()
      << QStringLiteral("session loaded from %1: %2 calibration dataset(s)")
             .arg(path)
             .arg(static_cast<int>(session_.calibration_datasets.size()));
  for (int i = 0; i < static_cast<int>(session_.calibration_datasets.size()); ++i) {
    logDatasetCatalogEntry(
        i, session_.calibration_datasets[static_cast<std::size_t>(i)],
        QStringLiteral("loaded"));
  }
  emit maskChanged();
  image_mask_ops_by_dataset_.clear();
  image_mask_pixels_by_dataset_.clear();
  ensureImageMaskStorage();
  pending_image_mask_polygon_ = {};
  setImageMaskPolygonPending(false);
  for (int i = 0; i < static_cast<int>(session_.calibration_datasets.size()); ++i) reloadImageMaskForDataset(i);
  session_.image_mask = {};
  emit imageMaskChanged();
  active_calibration_dataset_index_ = 0;
  emit calibrationDatasetsChanged();
  emitSessionUiState();
  emit correspondencesChanged();
  applySessionToViewer();
  refreshViewerAnnotationState();
  refreshActiveDatasetVisuals();
  return true;
}

/// Write session.yaml and related paths to a directory.
bool AppController::saveSession(const QString &directory) {
  if (worker_running_) return false;
  const QString dir = normalizedDirectoryPath(
      directory.isEmpty() ? session_directory_ : directory);
  if (dir.isEmpty()) {
    setStatus(QStringLiteral("Session directory is empty"));
    return false;
  }
  setSessionDirectory(dir);
  clc::prune_placeholder_calibration_datasets(session_);
  if (!clc::scan_time_duration_valid(session_.scan_time)) {
    const auto &active = activeDatasetEntry();
    if (clc::scan_time_duration_valid(active.scan_time)) session_.scan_time = active.scan_time;
  }
  session_.fusion_params.scan_time = session_.scan_time;
  if (session_.reference_scan_width > 0 && session_.reference_scan_height > 0) {
    session_.global_mask.width = session_.reference_scan_width;
    session_.global_mask.height = session_.reference_scan_height;
    session_.global_mask.ops = mask_ops_;
    if (mask_ops_.empty()) {
      session_.global_mask.ops.clear();
    }
  }
  rememberActiveScanMask();
  persistCalibrationImageMasksToSessionDir(dir);
  for (auto& recording : session_.recordings) {
    if (!recording.fusion_complete) continue;
    auto cached = recording_cloud_cache_.find(recording.id);
    if (cached == recording_cloud_cache_.end()) {
      auto cloud = std::make_shared<glim_cloud_fusion::DensePointCloud>();
      std::string error;
      if (!clc::load_fused_dense_pcd(recording.fused_cloud_path, *cloud, error)) {
        setStatus(QString::fromStdString(error));
        return false;
      }
      cached = recording_cloud_cache_.emplace(recording.id, std::move(cloud)).first;
    }
    const QFileInfo current(QString::fromStdString(recording.fused_cloud_path));
    if (recording.fused_cloud_path.empty() || !current.exists() || current.absolutePath() != QDir(dir).absolutePath()) {
      const auto artifact_id = recording.id + "-" + QUuid::createUuid().toString(QUuid::WithoutBraces).toStdString();
      const auto target = QFileInfo(defaultFusedCloudPathInSession(dir, artifact_id, false)).absoluteFilePath();
      std::string error;
      if (!clc::save_dense_pcd(target.toStdString(), *cached->second, error)) {
        setStatus(QString::fromStdString(error));
        return false;
      }
      recording.fused_cloud_path = target.toStdString();
    }
    for (auto& dataset : session_.calibration_datasets) {
      if (dataset.recording_id == recording.id) dataset.fused_cloud_path = recording.fused_cloud_path;
    }
  }
  persistFusedCloudsToSessionDir(dir);
  const QString path = dir + QStringLiteral("/session.yaml");
  const QString temporary = path + QStringLiteral(".") + QUuid::createUuid().toString(QUuid::WithoutBraces) + QStringLiteral(".tmp");
  if (!clc::save_session(temporary.toStdString(), session_)) {
    QFile::remove(temporary);
    setStatus(QStringLiteral("Failed to save session to %1").arg(path));
    return false;
  }
  QFile source(temporary);
  QSaveFile destination(path);
  if (!source.open(QIODevice::ReadOnly) || !destination.open(QIODevice::WriteOnly)) {
    QFile::remove(temporary);
    setStatus(QStringLiteral("Failed to replace session file"));
    return false;
  }
  const QByteArray contents = source.readAll();
  const bool saved = source.error() == QFileDevice::NoError && destination.write(contents) == contents.size() &&
                     destination.commit();
  source.close();
  QFile::remove(temporary);
  if (!saved) {
    setStatus(QStringLiteral("Failed to replace session file"));
    return false;
  }
  setStatus(QStringLiteral("Session saved"));
  return true;
}

/// AppController::browseSessionDirectory implementation.
QString AppController::browseSessionDirectory() {
  if (worker_running_) return session_directory_;
  const QString dir = QFileDialog::getExistingDirectory(
      nullptr, QStringLiteral("Session directory"), session_directory_);
  if (!dir.isEmpty()) {
    setSessionDirectory(dir);
  }
  return session_directory_;
}

/// AppController::browsePcdFile implementation.
QString AppController::browsePcdFile() {
  const QString path =
      pickPcdFileDialog(QStringLiteral("LiDAR scan file"), pcdDirectory());
  if (!path.isEmpty()) {
    setPcdDirectory(path);
  }
  return pcdDirectory();
}

/// AppController::browsePcdFolder implementation.
QString AppController::browsePcdFolder() {
  const QString path =
      pickPcdFolderDialog(QStringLiteral("LiDAR scan folder"), pcdDirectory());
  if (!path.isEmpty()) {
    setPcdDirectory(path);
  }
  return pcdDirectory();
}

/// AppController::browseImageFile implementation.
QString AppController::browseImageFile() {
  const QString file = QFileDialog::getOpenFileName(
      nullptr, QStringLiteral("Camera image"), imagePath(),
      QStringLiteral("Images (*.png *.jpg *.jpeg *.bmp *.tif *.tiff)"));
  if (!file.isEmpty()) {
    setImagePath(file);
  }
  return imagePath();
}

/// Load Intrinsics File from disk or session.
bool AppController::loadIntrinsicsFile(const QString &path) {
  const QString normalized = QFileInfo(path).absoluteFilePath();
  if (normalized.isEmpty()) {
    setStatus(QStringLiteral("Intrinsics path is empty"));
    return false;
  }
  std::string error;
  clc::CameraIntrinsics camera;
  try {
    if (!clc::load_camera_intrinsics_file(normalized.toStdString(), camera, error)) {
      setStatus(QString::fromStdString(error));
      return false;
    }
  } catch (const std::exception& exception) {
    setStatus(QString::fromUtf8(exception.what()));
    return false;
  }
  session_.camera = std::move(camera);
  session_.intrinsics_path = normalized.toStdString();
  if (usesLinkedProjection()) reprojectViewerCameraRgb();
  setStatus(QStringLiteral("Intrinsics loaded (%1)")
                .arg(QString::fromStdString(session_.camera.model)));
  qCInfo(lcClcDataset).noquote()
      << QStringLiteral("intrinsics loaded: path=%1 model=%2")
             .arg(normalized)
             .arg(QString::fromStdString(session_.camera.model));
  emit sessionPathsChanged();
  emit correspondencesChanged();
  emit calibrationDatasetsChanged();
  refreshViewerAnnotationState();
  return true;
}

bool AppController::ensureDatasetIntrinsics(const QString& path) {
  if (!path.trimmed().isEmpty()) {
    const QString normalized = QFileInfo(path).absoluteFilePath();
    if (normalized.toStdString() != session_.intrinsics_path || session_.camera.intrinsics.size() != 4) {
      if (!loadIntrinsicsFile(normalized)) return false;
    }
  }
  if (session_.camera.intrinsics.size() != 4) {
    setStatus(QStringLiteral("Camera intrinsics are required to add a dataset"));
    return false;
  }
  return true;
}

/// Attach the QML PointCloudItem and wire pick/pose signals.
void AppController::setViewer(QObject *viewer) {
  if (viewer_ == viewer) {
    return;
  }
  if (viewer_) {
    disconnect(viewer_, nullptr, this, nullptr);
  }
  viewer_ = viewer;
  auto *item = qobject_cast<psiviz::PointCloudItem *>(viewer_);
  if (!item) {
    setStatus(QStringLiteral(
        "3D viewer type mismatch; point cloud preview disabled"));
    return;
  }
  connect(item, &psiviz::PointCloudItem::pointPicked, this,
          &AppController::onPointPicked);
  connect(item, &psiviz::PointCloudItem::poseChanged, this,
          &AppController::onViewerPoseChanged);
  connect(this, &AppController::mainWorkTabChanged, this,
          &AppController::refreshViewerAnnotationState);
  syncCorrespondenceMarkers();
  refreshViewerAnnotationState();
  applySessionToViewer();
  if (!viewer_positions_.isEmpty()) {
    if (usesLinkedProjection()) {
      uploadViewerCloudBuffers(true);
      refreshViewerAnnotationState();
    } else {
      reprojectViewerCameraRgb(true);
    }
  } else if (!fused_cloud_.points.empty()) {
    uploadFusedCloudToViewer();
  } else if (preview_upload_pending_ ||
             !activeDatasetEntry().pcd_paths.empty()) {
    uploadPreviewScanToViewer();
  }
}

/// Recompute and push Preview Cloud From Mask to the UI or viewer.
void AppController::refreshPreviewCloudFromMask(bool preserve_view_state) {
  if (!fused_cloud_.points.empty()) {
    return;
  }
  uploadPreviewScanToViewer(preserve_view_state);
}

/// Send Lidar Scan To Viewer data to the point cloud viewer.
void AppController::uploadLidarScanToViewer(const clc::PointXYZITCloud &cloud,
                                            bool preserve_view_state) {
  auto *item = qobject_cast<psiviz::PointCloudItem *>(viewer_);
  if (!item || cloud.scan.points.empty()) {
    return;
  }
  const int n = static_cast<int>(cloud.scan.points.size());
  QVector<float> positions;
  QVector<float> scalars;
  QVector<float> rgb;
  positions.reserve(n * 3);
  scalars.reserve(n);
  rgb.reserve(n * 3);
  float min_v = std::numeric_limits<float>::infinity();
  float max_v = -std::numeric_limits<float>::infinity();
  for (int i = 0; i < n; ++i) {
    const auto &p = cloud.scan.points[i];
    if (!cloud.scan.keep.empty() &&
        i < static_cast<int>(cloud.scan.keep.size()) && !cloud.scan.keep[i]) {
      continue;
    }
    const float x = static_cast<float>(p.x());
    const float y = static_cast<float>(p.y());
    const float z = static_cast<float>(p.z());
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      continue;
    }
    positions << x << y << z;
    float scalar = 0.f;
    switch (viewer_scalar_channel_) {
    case 1:
      scalar = x;
      break;
    case 2:
      scalar = y;
      break;
    case 3:
      scalar = z;
      break;
    default:
      scalar = i < static_cast<int>(cloud.scan.intensities.size())
                   ? static_cast<float>(cloud.scan.intensities[i])
                   : 0.f;
      break;
    }
    scalars << scalar;
    rgb << 0.f << 0.f << 0.f;
    min_v = std::min(min_v, scalar);
    max_v = std::max(max_v, scalar);
  }
  if (positions.isEmpty()) {
    setPointCount(0);
    setStatus(QStringLiteral(
        "No finite points to show in 3D preview (check mask / PCD)"));
    return;
  }
  if (!preserve_view_state || !viewer_scalar_bounds_valid_) {
    if (std::isfinite(min_v) && std::isfinite(max_v) && max_v > min_v) {
      viewer_data_min_ = min_v;
      viewer_data_max_ = max_v;
      viewer_colormap_min_ = min_v;
      viewer_colormap_max_ = max_v;
    } else if (viewer_scalar_channel_ == 0) {
      viewer_data_min_ = 0.0;
      viewer_data_max_ = 255.0;
      viewer_colormap_min_ = 0.0;
      viewer_colormap_max_ = 255.0;
    } else {
      viewer_data_min_ = 0.0;
      viewer_data_max_ = 1.0;
      viewer_colormap_min_ = 0.0;
      viewer_colormap_max_ = 1.0;
    }
    viewer_scalar_bounds_valid_ = true;
    emit viewerColormapChanged();
  } else if (std::isfinite(min_v) && std::isfinite(max_v) && max_v > min_v) {
    const double new_data_min = static_cast<double>(min_v);
    const double new_data_max = static_cast<double>(max_v);
    if (new_data_min < viewer_data_min_ || new_data_max > viewer_data_max_) {
      viewer_data_min_ = std::min(viewer_data_min_, new_data_min);
      viewer_data_max_ = std::max(viewer_data_max_, new_data_max);
      emit viewerColormapChanged();
    }
  }
  item->setScalarMin(viewer_colormap_min_);
  item->setScalarMax(viewer_colormap_max_);
  viewer_color_points_valid_ = false;
  viewer_positions_ = positions;
  viewer_scalars_ = scalars;
  viewer_rgb_ = rgb;
  syncColorModelFromSession();
  reprojectViewerCameraRgb(true);
  const int shown = static_cast<int>(viewer_positions_.size() / 3);
  setPointCount(shown);
  setStatus(QStringLiteral("3D preview: %1 points (intensity)").arg(shown));
}

/// Send Preview Scan To Viewer data to the point cloud viewer.
void AppController::uploadPreviewScanToViewer(bool preserve_view_state) {
  if (fusion_blocked_ || activeDatasetEntry().pcd_paths.empty()) {
    preview_upload_pending_ = false;
    return;
  }
  if (!viewer_) {
    preview_upload_pending_ = true;
    return;
  }
  preview_upload_pending_ = false;
  clc::PointXYZITCloud cloud;
  std::string err;
  if (!loadFirstReadableScan(cloud, err)) {
    setStatus(QString::fromStdString(err.empty() ? "failed to load preview scan"
                                                 : err));
    setPointCount(0);
    return;
  }
  cloud.scan = clc::to_lidar_scan_masked(cloud, global_mask_pixels_, 0.0,
                                         session_.global_mask.min_range, session_.global_mask.max_range);
  uploadLidarScanToViewer(cloud, preserve_view_state);
}

/// Send Dense Cloud To Viewer data to the point cloud viewer.
void AppController::uploadDenseCloudToViewer(
    const glim_cloud_fusion::DensePointCloud &cloud, bool preserve_view_state, bool geometry_changed) {
  auto *item = qobject_cast<psiviz::PointCloudItem *>(viewer_);
  if ((!item && !usesLinkedProjection()) || cloud.points.empty()) {
    return;
  }
  QVector<float> positions;
  QVector<float> scalars;
  const int n = static_cast<int>(cloud.points.size());
  if (geometry_changed) positions.reserve(n * 3);
  scalars.reserve(n);
  float min_v = std::numeric_limits<float>::infinity();
  float max_v = -std::numeric_limits<float>::infinity();
  for (int i = 0; i < n; ++i) {
    const auto &p = cloud.points[i];
    if (geometry_changed) {
      positions << static_cast<float>(p.x()) << static_cast<float>(p.y())
                << static_cast<float>(p.z());
    }
    float scalar = 0.f;
    switch (viewer_scalar_channel_) {
    case 1:
      scalar = static_cast<float>(p.x());
      break;
    case 2:
      scalar = static_cast<float>(p.y());
      break;
    case 3:
      scalar = static_cast<float>(p.z());
      break;
    default:
      scalar = i < static_cast<int>(cloud.intensities.size())
                   ? static_cast<float>(cloud.intensities[i])
                   : 0.f;
      break;
    }
    scalars << scalar;
    if (std::isfinite(scalar)) {
      min_v = std::min(min_v, scalar);
      max_v = std::max(max_v, scalar);
    }
  }
  if (!preserve_view_state || !viewer_scalar_bounds_valid_) {
    if (std::isfinite(min_v) && std::isfinite(max_v) && max_v > min_v) {
      viewer_data_min_ = min_v;
      viewer_data_max_ = max_v;
      viewer_colormap_min_ = min_v;
      viewer_colormap_max_ = max_v;
    } else if (viewer_scalar_channel_ == 0) {
      viewer_data_min_ = 0.0;
      viewer_data_max_ = 255.0;
      viewer_colormap_min_ = 0.0;
      viewer_colormap_max_ = 255.0;
    }
    viewer_scalar_bounds_valid_ = true;
    emit viewerColormapChanged();
  } else if (std::isfinite(min_v) && std::isfinite(max_v) && max_v > min_v) {
    const double new_data_min = static_cast<double>(min_v);
    const double new_data_max = static_cast<double>(max_v);
    if (new_data_min < viewer_data_min_ || new_data_max > viewer_data_max_) {
      viewer_data_min_ = std::min(viewer_data_min_, new_data_min);
      viewer_data_max_ = std::max(viewer_data_max_, new_data_max);
      emit viewerColormapChanged();
    }
  }
  viewer_scalars_ = std::move(scalars);
  if (!geometry_changed) {
    uploadViewerCloudBuffers(false);
    return;
  }
  viewer_color_points_valid_ = false;
  viewer_positions_ = std::move(positions);
  viewer_rgb_.fill(0.f, viewer_positions_.size());
  if (usesLinkedProjection()) color_model_ = {};
  reprojectViewerCameraRgb(true);
  setPointCount(static_cast<int>(cloud.points.size()));
}

/// Send Fused Cloud To Viewer data to the point cloud viewer.
void AppController::uploadFusedCloudToViewer() {
  uploadDenseCloudToViewer(fused_cloud_, false);
}

/// Save Inspection Colored Pcd to a user-chosen file path.
QString AppController::exportInspectionColoredPcd() {
  if (main_work_tab_ != 3) {
    setStatus(QStringLiteral(
        "Switch to the Inspection tab to export inspection clouds"));
    return {};
  }
  return exportFusedPcd();
}

/// Copy Correspondence Markers between session model and UI.
void AppController::syncCorrespondenceMarkers() {
  auto *item = qobject_cast<psiviz::PointCloudItem *>(viewer_);
  if (!item) {
    return;
  }
  if (main_work_tab_ == 3 || !item->hasPointCloudContent()) {
    item->clearSphereMarkers();
    return;
  }
  const double marker_radius = 0.05;

  item->setMarkerSphereRadius(marker_radius);
  QVector<double> positions;
  if (active_calibration_dataset_index_ >= 0 &&
      active_calibration_dataset_index_ < static_cast<int>(session_.calibration_datasets.size())) {
    const auto& ds = session_.calibration_datasets[static_cast<std::size_t>(active_calibration_dataset_index_)];
    for (const auto &c : ds.correspondences) {
      const auto p = clc::transformPoint(viewer_world_from_lidar_, {c.x, c.y, c.z});
      positions << p.x << p.y << p.z;
    }
  }
  item->setSphereMarkerPositions(positions);
  if (pending_correspondence_3d_) {
    const auto p = clc::transformPoint(viewer_world_from_lidar_, *pending_correspondence_3d_);
    item->setPendingSphereMarker(p.x, p.y, p.z);
  } else {
    item->clearPendingSphereMarker();
  }
}

/// AppController::finalizePendingCorrespondenceIfReady implementation.
void AppController::finalizePendingCorrespondenceIfReady() {
  if (!pending_correspondence_3d_.has_value() ||
      !pending_correspondence_2d_.has_value()) {
    return;
  }
  ensureActiveCalibrationDataset();
  auto &ds = activeDatasetEntry();
  clc::PointCorrespondence c;
  c.u = pending_correspondence_2d_->first;
  c.v = pending_correspondence_2d_->second;
  c.x = pending_correspondence_3d_->x;
  c.y = pending_correspondence_3d_->y;
  c.z = pending_correspondence_3d_->z;
  ds.correspondences.push_back(c);
  pending_correspondence_3d_.reset();
  pending_correspondence_2d_.reset();
  selected_correspondence_row_ = -1;
  emit correspondencesChanged();
  qCInfo(lcClcLabeling).noquote()
      << QStringLiteral(
             "correspondence added dataset=%1 u=%2 v=%3 x=%4 y=%5 z=%6 "
             "(session total %7)")
             .arg(QString::fromStdString(ds.id))
             .arg(c.u, 0, 'f', 2)
             .arg(c.v, 0, 'f', 2)
             .arg(c.x, 0, 'g', 6)
             .arg(c.y, 0, 'g', 6)
             .arg(c.z, 0, 'g', 6)
             .arg(correspondenceCount());
  setStatus(QStringLiteral("Correspondence added (%1 total)")
                .arg(correspondenceCount()));
}

/// Handle a 3D pick from the viewer for correspondence pairing.
void AppController::onPointPicked(double x, double y, double z) {
  const auto point = clc::transformPoint(clc::inverseRigid(viewer_world_from_lidar_), {x, y, z});
  x = point.x;
  y = point.y;
  z = point.z;
  qCInfo(lcClcLabeling).noquote()
      << QStringLiteral("3D pick: x=%1 y=%2 z=%3")
             .arg(x, 0, 'f', 4)
             .arg(y, 0, 'f', 4)
             .arg(z, 0, 'f', 4);
  if (main_work_tab_ == 3) {
    setStatus(QStringLiteral(
        "Correspondence picking is only available outside Inspection"));
    return;
  }
  if (main_work_tab_ != 1) {
    return;
  }
  if (!pickingAllowed()) {
    return;
  }
  if (pending_correspondence_2d_ && usesLinkedProjection()) refreshLinkedImageFiles();
  if (selected_correspondence_row_ >= 0) {
    int cursor = 0;
    for (int di = 0;
         di < static_cast<int>(session_.calibration_datasets.size()); ++di) {
      auto &row_ds =
          session_.calibration_datasets[static_cast<std::size_t>(di)];
      const int count = static_cast<int>(row_ds.correspondences.size());
      if (selected_correspondence_row_ >= cursor &&
          selected_correspondence_row_ < cursor + count) {
        if (di != active_calibration_dataset_index_) {
          setStatus(QStringLiteral(
              "Switch to that dataset to edit its correspondences"));
          return;
        }
        auto &c = row_ds.correspondences[static_cast<std::size_t>(
            selected_correspondence_row_ - cursor)];
        c.x = x;
        c.y = y;
        c.z = z;
        pending_correspondence_3d_.reset();
        pending_correspondence_2d_.reset();
        emit correspondencesChanged();
        qCInfo(lcClcLabeling).noquote()
            << QStringLiteral(
                   "correspondence 3D updated dataset=%1 row=%2 x=%3 y=%4 z=%5")
                   .arg(QString::fromStdString(row_ds.id))
                   .arg(selected_correspondence_row_ - cursor)
                   .arg(x, 0, 'g', 6)
                   .arg(y, 0, 'g', 6)
                   .arg(z, 0, 'g', 6);
        setStatus(QStringLiteral("Updated 3D point for selected correspondence "
                                 "— Shift+click image to update pixel"));
        return;
      }
      cursor += count;
    }
  }
  pending_correspondence_3d_ = clc::Vec3d{x, y, z};
  if (pending_correspondence_2d_.has_value()) {
    finalizePendingCorrespondenceIfReady();
    return;
  }
  emit correspondencesChanged();
  setStatus(QStringLiteral("3D point picked — click the matching location "
                           "on the camera image"));
}

/// AppController::pickImageCorrespondence implementation.
void AppController::pickImageCorrespondence(double u, double v) {
  if (worker_running_) return;
  if (main_work_tab_ != 1 || !pickingAllowed()) {
    return;
  }
  const auto preview_revision = camera_preview_revision_;
  if (usesLinkedProjection()) refreshLinkedImageFiles();
  if (preview_revision != camera_preview_revision_) return;
  qCInfo(lcClcLabeling).noquote()
      << QStringLiteral("image pick: u=%1 v=%2").arg(u, 0, 'f', 2).arg(v, 0, 'f', 2);
  ensureActiveCalibrationDataset();
  auto &ds = activeDatasetEntry();
  if (selected_correspondence_row_ >= 0) {
    int cursor = 0;
    for (int di = 0;
         di < static_cast<int>(session_.calibration_datasets.size()); ++di) {
      auto &row_ds =
          session_.calibration_datasets[static_cast<std::size_t>(di)];
      const int count = static_cast<int>(row_ds.correspondences.size());
      if (selected_correspondence_row_ >= cursor &&
          selected_correspondence_row_ < cursor + count) {
        if (di != active_calibration_dataset_index_) {
          setStatus(QStringLiteral(
              "Switch to that dataset to edit its correspondences"));
          return;
        }
        auto &c = row_ds.correspondences[static_cast<std::size_t>(
            selected_correspondence_row_ - cursor)];
        c.u = u;
        c.v = v;
        if (pending_correspondence_3d_) {
          c.x = (*pending_correspondence_3d_).x;
          c.y = (*pending_correspondence_3d_).y;
          c.z = (*pending_correspondence_3d_).z;
          pending_correspondence_3d_.reset();
        }
        pending_correspondence_2d_.reset();
        emit correspondencesChanged();
        qCInfo(lcClcLabeling).noquote()
            << QStringLiteral(
                   "correspondence image updated dataset=%1 row=%2 u=%3 v=%4")
                   .arg(QString::fromStdString(row_ds.id))
                   .arg(selected_correspondence_row_ - cursor)
                   .arg(u, 0, 'f', 2)
                   .arg(v, 0, 'f', 2);
        return;
      }
      cursor += count;
    }
  }
  pending_correspondence_2d_ = std::make_pair(u, v);
  if (pending_correspondence_3d_.has_value()) {
    finalizePendingCorrespondenceIfReady();
    return;
  }
  emit correspondencesChanged();
  setStatus(QStringLiteral(
      "Image point picked — Shift+click the matching 3D point in the viewer"));
}

/// Reset Correspondences to empty defaults.
void AppController::clearCorrespondences() {
  if (worker_running_) return;
  ensureActiveCalibrationDataset();
  const QString dataset_id = QString::fromStdString(activeDatasetEntry().id);
  activeDatasetEntry().correspondences.clear();
  pending_correspondence_3d_.reset();
  pending_correspondence_2d_.reset();
  selected_correspondence_row_ = -1;
  emit correspondencesChanged();
  qCInfo(lcClcLabeling).noquote()
      << QStringLiteral("correspondences cleared for dataset=%1").arg(dataset_id);
  setStatus(QStringLiteral("Correspondences cleared for active dataset"));
}

QString AppController::automaticModelDirectory() const {
  return session_.automatic_model_directory.empty() ? defaultAutomaticModelDirectory()
      : QString::fromStdString(session_.automatic_model_directory);
}

void AppController::setAutomaticModelDirectory(const QString& path) {
  if (worker_running_) return;
  session_.automatic_model_directory = path.toStdString();
  emit correspondencesChanged();
}

void AppController::setLidarMountedUpsideDown(bool value) {
  if (worker_running_) return;
  session_.lidar_mounted_upside_down = value;
  emit correspondencesChanged();
}

void AppController::setAutomaticRansacIterations(int value) {
  if (worker_running_ || value < 1 || value > 1000000) return;
  session_.automatic_ransac_iterations = value;
  emit correspondencesChanged();
}
void AppController::setAutomaticPixelThreshold(double value) {
  if (worker_running_ || !std::isfinite(value) || value <= 0 || value > 1000) return;
  session_.automatic_pixel_threshold = value;
  emit correspondencesChanged();
}
void AppController::setAutomaticMinInliers(int value) {
  if (worker_running_ || value < 3 || value > 100000) return;
  session_.automatic_min_inliers = value;
  emit correspondencesChanged();
}
void AppController::setAutomaticMinFraction(double value) {
  if (worker_running_ || !std::isfinite(value) || value < 0 || value > 1) return;
  session_.automatic_min_fraction = value;
  emit correspondencesChanged();
}

void AppController::browseAutomaticModelDirectory() {
  if (worker_running_) return;
  const QString path = QFileDialog::getExistingDirectory(nullptr, QStringLiteral("Choose model directory"),
                                                         automaticModelDirectory());
  if (!path.isEmpty()) setAutomaticModelDirectory(path);
}

void AppController::downloadAutomaticModels() {
  if (worker_running_) return;
  struct DownloadState {
    QByteArray data[2];
    QString error;
    int completed = 0;
  };
  auto state = std::make_shared<DownloadState>();
  auto* manager = new QNetworkAccessManager(this);
  const QString base = QStringLiteral("https://huggingface.co/bukuroo/ALIKED-LightGlue-ONNX/resolve/1c577ac/");
  const QString names[] = {QStringLiteral("aliked-n16rot-top1k-640.onnx"),
                           QStringLiteral("lightglue_for_aliked.onnx")};
  const QByteArray hashes[] = {"b46868de0794ea0f2d878985d99dc17d3639dfab85d852994254a4cdf0cdc0ea",
                                "33fffedd24f39f25b139fb66f9090481d276799cef7b0ea56eb6bc0986987c38"};
  const qint64 sizes[] = {6438045, 45844463};
  setWorkerRunning(true);
  setStatus(QStringLiteral("Downloading automatic alignment models..."));
  for (int i = 0; i < 2; ++i) {
    QNetworkRequest request{QUrl(base + names[i])};
    request.setAttribute(QNetworkRequest::RedirectPolicyAttribute, QNetworkRequest::NoLessSafeRedirectPolicy);
    request.setTransferTimeout(120000);
    auto* reply = manager->get(request);
    connect(reply, &QNetworkReply::downloadProgress, this, [reply, limit = sizes[i]](qint64 received, qint64) {
      if (received > limit) reply->abort();
    });
    connect(reply, &QNetworkReply::finished, this, [this, state, manager, reply, i, expected = hashes[i], size = sizes[i]] {
      if (reply->error() != QNetworkReply::NoError) {
        state->error = reply->errorString();
      } else {
        state->data[i] = reply->readAll();
        if (state->data[i].size() != size || QCryptographicHash::hash(state->data[i], QCryptographicHash::Sha256).toHex() != expected)
          state->error = QStringLiteral("Downloaded model failed its integrity check");
      }
      reply->deleteLater();
      if (++state->completed != 2) return;
      manager->deleteLater();
      const QString directory = defaultAutomaticModelDirectory();
      if (state->error.isEmpty() && !QDir().mkpath(directory))
        state->error = QStringLiteral("Could not create model directory: %1").arg(directory);
      const QString files[] = {QStringLiteral("aliked.onnx"), QStringLiteral("lightglue.onnx")};
      for (int n = 0; n < 2 && state->error.isEmpty(); ++n) {
        QSaveFile file(QDir(directory).filePath(files[n]));
        if (!file.open(QIODevice::WriteOnly) || file.write(state->data[n]) != state->data[n].size() || !file.commit())
          state->error = QStringLiteral("Could not save model: %1").arg(file.errorString());
      }
      if (state->error.isEmpty()) {
        QJsonObject manifest{{"version", 1}, {"variant", "aliked-n16rot-lightglue"}, {"size", 640}, {"features", 1000},
          {"extractor_sha256", QStringLiteral("b46868de0794ea0f2d878985d99dc17d3639dfab85d852994254a4cdf0cdc0ea")},
          {"matcher_sha256", QStringLiteral("33fffedd24f39f25b139fb66f9090481d276799cef7b0ea56eb6bc0986987c38")}};
        QSaveFile file(QDir(directory).filePath(QStringLiteral("model_contract.json")));
        const QByteArray json = QJsonDocument(manifest).toJson();
        if (!file.open(QIODevice::WriteOnly) || file.write(json) != json.size() || !file.commit())
          state->error = QStringLiteral("Could not save model manifest: %1").arg(file.errorString());
      }
      setWorkerRunning(false);
      if (!state->error.isEmpty()) {
        setStatus(QStringLiteral("Model download failed: %1").arg(state->error));
      } else {
        setAutomaticModelDirectory(directory);
        setStatus(QStringLiteral("Automatic alignment models downloaded to %1").arg(directory));
      }
      emit correspondencesChanged();
    });
  }
}

void AppController::computeInitialAlignment() {
  if (worker_running_) return;
  if (initial_alignment_method_ == 0) {
    estimateInitialGuessFromCorrespondences();
    return;
  }
  if (!canComputeInitialAlignment()) return;
  struct Source {
    clc::DatasetEntry dataset;
    std::string cloud_path;
    std::shared_ptr<glim_cloud_fusion::DensePointCloud> memory_cloud;
    clc::Mat4d world_from_lidar = clc::Mat4d::identity();
    bool recording = false;
    std::vector<uint8_t> image_mask;
    std::vector<std::uint8_t> scan_mask;
    double min_range = 0.0;
    double max_range = 0.0;
  };
  std::vector<Source> sources;
  ensureImageMaskStorage();
  int skipped = 0;
  for (int index = 0; index < static_cast<int>(session_.calibration_datasets.size()); ++index) {
    const auto& ds = session_.calibration_datasets[index];
    if (!calibrationDatasetHasUsableCloud(index) || ds.image_path.empty()) {
      ++skipped;
      continue;
    }
    Source source;
    source.dataset = ds;
    source.image_mask = image_mask_pixels_by_dataset_[ds.id];
    if (!ds.recording_id.empty()) {
      const auto* recording = recordingForDataset(ds);
      std::string error;
      if (!recording || !recordingDatasetPose(ds, source.world_from_lidar, error)) {
        setStatus(QString::fromStdString(error));
        return;
      }
      source.recording = true;
      source.cloud_path = recording->fused_cloud_path;
      if (source.cloud_path.empty() || !std::filesystem::exists(source.cloud_path)) {
        source.cloud_path.clear();
        auto cached = recording_cloud_cache_.find(recording->id);
        if (cached != recording_cloud_cache_.end()) source.memory_cloud = cached->second;
      }
    } else if (!ds.fused_cloud_path.empty() && std::filesystem::exists(ds.fused_cloud_path))
      source.cloud_path = ds.fused_cloud_path;
    else if (fused_cloud_dataset_index_ && *fused_cloud_dataset_index_ == index &&
             !fused_cloud_.points.empty())
      source.memory_cloud = std::make_shared<glim_cloud_fusion::DensePointCloud>(fused_cloud_);
    else if (auto it = calibration_fused_cloud_memory_cache_.find(index);
             it != calibration_fused_cloud_memory_cache_.end())
      source.memory_cloud = std::make_shared<glim_cloud_fusion::DensePointCloud>(it->second);
    if (!source.memory_cloud && source.cloud_path.empty() && ds.pcd_paths.size() == 1) {
      int width = 0, height = 0;
      std::string mask_error;
      if (!clc::read_pcd_dimensions(ds.pcd_paths.front(), width, height, mask_error)) {
        setStatus(QString::fromStdString(mask_error));
        return;
      }
      clc::GlobalMaskMeta meta;
      const auto mask = std::find_if(session_.scan_masks.begin(), session_.scan_masks.end(),
          [&](const clc::GlobalMaskMeta& item) { return item.width == width && item.height == height; });
      if (session_.global_mask.width == width && session_.global_mask.height == height) {
        meta = session_.global_mask;
        source.scan_mask = global_mask_pixels_;
      } else if (mask != session_.scan_masks.end()) {
        meta = *mask;
        if ((!meta.ops.empty() || !meta.path.empty()) &&
            !clc::rasterize_global_mask(meta, session_directory_.toStdString(), source.scan_mask, mask_error)) {
          setStatus(QString::fromStdString(mask_error));
          return;
        }
      }
      source.min_range = meta.min_range;
      source.max_range = meta.max_range;
    }
    sources.push_back(std::move(source));
  }
  if (sources.empty()) {
    setStatus(QStringLiteral("No ready calibration datasets"));
    return;
  }
  clc::AutomaticAlignmentInput input;
  input.camera = camera::create_camera(session_.camera.model, session_.camera.intrinsics,
                                       session_.camera.distortion_coeffs);
  input.options.equirectangular_camera = session_.camera.model == "equirectangular";
  input.options.lidar_mounted_upside_down = session_.lidar_mounted_upside_down;
  input.options.iterations = session_.automatic_ransac_iterations;
  input.options.pixel_threshold = session_.automatic_pixel_threshold;
  input.options.min_inliers = session_.automatic_min_inliers;
  input.options.min_fraction = session_.automatic_min_fraction;
  QString model_path = automaticModelDirectory();
  if (QDir::isRelativePath(model_path)) model_path = QDir(session_directory_).absoluteFilePath(model_path);
  QDir models(model_path);
  input.options.extractor_path = models.filePath(QStringLiteral("aliked.onnx")).toStdString();
  input.options.matcher_path = models.filePath(QStringLiteral("lightglue.onnx")).toStdString();
  input.options.manifest_path = models.filePath(QStringLiteral("model_contract.json")).toStdString();
  worker_cancel_requested_ = false;
  automatic_alignment_running_ = true;
  setWorkerRunning(true);
  setStatus(QStringLiteral("Preparing automatic matching..."));
  joinWorker();
  worker_ = std::make_unique<std::thread>(
      [this, input = std::move(input), sources = std::move(sources), skipped]() mutable {
        const auto cancelled = [this]() { return worker_cancel_requested_.load(); };
        clc::AutomaticAlignmentResult result;
        try {
          for (const auto& source : sources) {
            if (cancelled()) {
              result.cancelled = true;
              result.message = "cancelled";
              break;
            }
            auto image = cv::imread(source.dataset.image_path, cv::IMREAD_COLOR);
            if (image.empty()) throw std::runtime_error("cannot load image: " + source.dataset.image_path);
            if (!source.image_mask.empty() && (source.dataset.image_mask.width != image.cols ||
                                               source.dataset.image_mask.height != image.rows ||
                                               source.image_mask.size() != size_t(image.total())))
              throw std::runtime_error("image mask dimensions do not match dataset");
            if (source.image_mask.empty() && !source.dataset.image_mask.path.empty())
              throw std::runtime_error("cannot load image mask: " + source.dataset.image_mask.path);
            glim_cloud_fusion::DensePointCloud cloud;
            std::string error;
            if (source.memory_cloud)
              cloud = *source.memory_cloud;
            else if (!source.cloud_path.empty()) {
              if (!clc::load_fused_dense_pcd(source.cloud_path, cloud, error))
                throw std::runtime_error(error);
            } else if (source.dataset.pcd_paths.size() == 1) {
              clc::PointXYZITCloud scan;
              if (!clc::load_pcd_xyzit(source.dataset.pcd_paths.front(), scan, error, false))
                throw std::runtime_error(error);
              const auto filtered = clc::to_lidar_scan_masked(scan, source.scan_mask, 0.0, source.min_range, source.max_range);
              for (std::size_t i = 0; i < filtered.points.size(); ++i) {
                if (!filtered.keep.empty() && !filtered.keep[i]) continue;
                const auto& point = filtered.points[i];
                cloud.points.emplace_back(point.x(), point.y(), point.z());
                cloud.intensities.push_back(i < filtered.intensities.size() ? filtered.intensities[i] : 0.0);
              }
              clc::equalize_dense_cloud_intensities(cloud);
            } else
              throw std::runtime_error("fused cloud missing for dataset: " + source.dataset.id);
            if (source.recording) clc::transform_dense_cloud_from_world(cloud, source.world_from_lidar);
            input.datasets.push_back(
                {source.dataset.id, image, clc::dense_cloud_to_nid_frame(cloud), source.image_mask});
          }
          if (!result.cancelled)
            result = clc::compute_automatic_initial_guess(
                input,
                [this](const std::string& phase) {
                  QMetaObject::invokeMethod(
                      this,
                      [this, phase]() {
                        if (worker_running_) setStatus(QString::fromStdString(phase));
                      },
                      Qt::QueuedConnection);
                },
                cancelled);
        } catch (const std::exception& e) {
          result.message = e.what();
        }
        QMetaObject::invokeMethod(
            this,
            [this, result, skipped]() {
              if (worker_cancel_requested_.load() || result.cancelled) {
                setWorkerRunning(false);
                applySessionToViewer();
                setStatus(QStringLiteral("Automatic matching cancelled"));
                return;
              }
              if (!result.ok) {
                setWorkerRunning(false);
                setStatus(QString::fromStdString(result.message));
                return;
              }
              std::string apply_error;
              if (!clc::apply_automatic_alignment_result(session_, result, apply_error)) {
                setWorkerRunning(false);
                setStatus(QString::fromStdString(apply_error));
                return;
              }
              setWorkerRunning(false);
              emit correspondencesChanged();
              emit calibrationDatasetsChanged();
              applySessionToViewer();
              refreshViewerAnnotationState();
              reprojectViewerCameraRgb();
              QStringList counts;
              for (const auto& ds : result.datasets)
                counts << QStringLiteral("%1: %2/%3")
                              .arg(QString::fromStdString(ds.id))
                              .arg(ds.inlier_count)
                              .arg(ds.candidate_count);
              setStatus(QStringLiteral("Automatic alignment: %1; skipped %2")
                            .arg(counts.join(QStringLiteral(", ")))
                            .arg(skipped));
            },
            Qt::QueuedConnection);
      });
}

/// AppController::estimateInitialGuessFromCorrespondences implementation.
void AppController::estimateInitialGuessFromCorrespondences() {
  if (worker_running_) return;
  if (session_.camera.intrinsics.empty()) {
    setStatus(QStringLiteral(
        "Load camera intrinsics before estimating initial guess"));
    return;
  }
  clc::ManualGuessInput input;
  input.camera =
      camera::create_camera(session_.camera.model, session_.camera.intrinsics,
                            session_.camera.distortion_coeffs);
  for (const auto &ds : session_.calibration_datasets) {
    for (const auto &c : ds.correspondences) {
      input.correspondences.push_back(c);
    }
  }
  qCInfo(lcClcLabeling).noquote()
      << QStringLiteral("initial guess from %1 correspondences across datasets")
             .arg(static_cast<int>(input.correspondences.size()));
  input.gizmo_T_camera_lidar = session_.T_camera_lidar;
  clc::InitialGuessResult result;
  try {
    result = clc::compute_manual_initial_guess(input);
  } catch (const std::exception &e) {
    setStatus(QString::fromUtf8(e.what()));
    return;
  }
  if (!result.ok) {
    setStatus(QString::fromStdString(result.message));
    return;
  }
  session_.T_camera_lidar_initial = result.T_camera_lidar;
  session_.T_camera_lidar = result.T_camera_lidar;
  session_.extrinsic_available = true;
  applySessionToViewer();
  refreshViewerAnnotationState();
  reprojectViewerCameraRgb();
  setStatus(QString::fromStdString(result.message));
}

/// React to Viewer Pose Changed.
void AppController::onViewerPoseChanged() {
  if (worker_running_ || (usesLinkedProjection() && !viewer_recording_pose_valid_)) return;
  auto *item = qobject_cast<psiviz::PointCloudItem *>(viewer_);
  if (!item) {
    return;
  }
  const QVariantList m = item->poseMatrix();
  if (m.size() != 16) {
    return;
  }
  clc::Mat4d T = clc::Mat4d::identity();
  int k = 0;
  for (int c = 0; c < 4; ++c) {
    for (int r = 0; r < 4; ++r) {
      T(r, c) = m[k++].toDouble();
    }
  }
  session_.T_camera_lidar_initial = viewer_recording_id_.empty()
      ? T : clc::multiply(clc::inverseRigid(T), viewer_world_from_lidar_);
  session_.T_camera_lidar = session_.T_camera_lidar_initial;
  session_.extrinsic_available = true;
  refreshViewerAnnotationState();
  reprojectViewerCameraRgb();
}

/// Run multi-scan fusion on a background thread for the active dataset.
void AppController::runFusion() {
  if (worker_running_) {
    return;
  }
  if (clc::dataset_is_single_scan(activeDatasetEntry()) && activeDatasetEntry().recording_id.empty()) {
    setStatus(QStringLiteral("Fusion is not used for single-scan datasets"));
    return;
  }
  if (fusion_blocked_) {
    setStatus(fusion_block_reason_.isEmpty()
                  ? QStringLiteral("Fusion blocked: fix PCD scan geometry")
                  : QStringLiteral("Fusion blocked: %1").arg(fusion_block_reason_));
    return;
  }
  if (!repopulateActiveDatasetPcdCatalogIfEmpty()) {
    if (activeDatasetEntry().pcd_paths.empty() && fusion_block_reason_.isEmpty()) {
      setStatus(QStringLiteral("No PCD files loaded"));
    }
    return;
  }
  const auto &catalog = activeDatasetEntry().pcd_paths;
  const auto &fusion_scan_time = activeDatasetEntry().fusion_params.scan_time;
  if (!clc::dataset_is_single_scan(activeDatasetEntry()) &&
      !clc::scan_time_duration_valid(fusion_scan_time)) {
    setStatus(QStringLiteral(
        "Set scan duration (seconds) in Scan time before fusion"));
    return;
  }
  worker_cancel_requested_ = false;
  setWorkerRunning(true);
  setStatus(QStringLiteral("Fusion running..."));
  joinWorker();
  int ref_w = 0;
  int ref_h = 0;
  ref_w = session_.reference_scan_width;
  ref_h = session_.reference_scan_height;
  syncActiveDatasetFusionToSession();
  const bool fusion_is_inspection = main_work_tab_ == 3;
  if (fusion_is_inspection) {
    session_.ensurePrimaryInspection();
  }
  const int fusion_dataset_index =
      fusion_is_inspection ? active_inspection_dataset_index_ : active_calibration_dataset_index_;
  const std::string fusion_dataset_id = activeDatasetEntry().id;
  const std::string fusion_recording_id = fusion_is_inspection ? std::string{} : activeDatasetEntry().recording_id;
  if (!fusion_recording_id.empty()) {
    auto recording = std::find_if(session_.recordings.begin(), session_.recordings.end(),
        [&](const clc::RecordingEntry& value) { return value.id == fusion_recording_id; });
    if (recording == session_.recordings.end()) {
      setWorkerRunning(false);
      setStatus(QStringLiteral("Recording is missing"));
      return;
    }
    recording->fusion_complete = false;
    recording->scan_poses.clear();
    recording->fused_cloud_path.clear();
    recording_cloud_cache_.erase(fusion_recording_id);
    for (auto& dataset : session_.calibration_datasets) {
      if (dataset.recording_id == fusion_recording_id) {
        dataset.fusion_complete = false;
        dataset.fused_cloud_path.clear();
      }
    }
    clearFusedCloudCache();
    emit calibrationDatasetsChanged();
  }
  const auto fusion_params = activeDatasetEntry().fusion_params;
  const std::vector<std::uint8_t> mask_pixels = global_mask_pixels_;
  const double min_range = session_.global_mask.min_range;
  const double max_range = session_.global_mask.max_range;
  worker_ = std::make_unique<std::thread>([this, catalog, ref_w, ref_h,
                                           fusion_params, mask_pixels, min_range, max_range,
                                           fusion_dataset_index,
                                           fusion_dataset_id, fusion_recording_id,
                                           fusion_is_inspection]() {
    try {
    auto params = fusion_params;
    params.scan_time = fusion_params.scan_time;
    const int total_scans = static_cast<int>(catalog.size());
    const bool check_filename_stamp = catalog.size() > 1;

    const auto is_cancelled = [this]() { return worker_cancel_requested_.load(); };

    std::vector<glim_cloud_fusion::LidarScan> scans;
    for (const auto &path : catalog) {
      if (is_cancelled()) {
        QMetaObject::invokeMethod(
            this,
            [this]() {
              setWorkerRunning(false);
              setStatus(QStringLiteral("Fusion cancelled"));
              emit fusionFinished(false, QStringLiteral("Fusion cancelled"));
            },
            Qt::QueuedConnection);
        return;
      }
      clc::PointXYZITCloud cloud;
      std::string err;
      if (!clc::load_pcd_xyzit(path, cloud, err, check_filename_stamp)) {
        QMetaObject::invokeMethod(
            this,
            [this, err]() {
              setWorkerRunning(false);
              setStatus(QString::fromStdString(err));
              emit fusionFinished(false, QString::fromStdString(err));
            },
            Qt::QueuedConnection);
        return;
      }
      if (ref_w > 0 && (cloud.width != ref_w || cloud.height != ref_h)) {
        const std::string dim_err = "scan dimension mismatch in " + path;
        QMetaObject::invokeMethod(
            this,
            [this, dim_err]() {
              setWorkerRunning(false);
              setStatus(QString::fromStdString(dim_err));
              emit fusionFinished(false, QString::fromStdString(dim_err));
            },
            Qt::QueuedConnection);
        return;
      }
      scans.push_back(clc::to_lidar_scan_masked(cloud, mask_pixels, 0.0, min_range, max_range));
    }

    const bool integrator_debug = params.integrator_debug;
    const auto result = clc::run_fusion(
        scans, params,
        [this, integrator_debug](const glim_cloud_fusion::FusionProgress &p) {
          if (integrator_debug && p.integrator.has_value()) {
            glim_cloud_fusion::print_fusion_integrator_diagnostics(
                std::cerr, p.scan_index, *p.integrator);
          }
          QMetaObject::invokeMethod(
              this,
              [this, p]() {
                setStatus(QStringLiteral("Fusion %1/%2: %3")
                              .arg(p.scan_index)
                              .arg(p.total_scans)
                              .arg(QString::fromStdString(p.stage)));
              },
              Qt::QueuedConnection);
        },
        is_cancelled);

    QMetaObject::invokeMethod(
        this,
        [this, result, fusion_dataset_index, fusion_dataset_id, fusion_recording_id,
         fusion_is_inspection]() {
          setWorkerRunning(false);
          if (result.error == glim_cloud_fusion::FusionError::Cancelled) {
            setStatus(QStringLiteral("Fusion cancelled"));
            emit fusionFinished(false, QStringLiteral("Fusion cancelled"));
            return;
          }
          if (result.error != glim_cloud_fusion::FusionError::Ok) {
            setStatus(QString::fromStdString(result.message));
            emit fusionFinished(false, QString::fromStdString(result.message));
            return;
          }
          clc::DatasetEntry *target_ds = nullptr;
          if (fusion_is_inspection) {
            if (fusion_dataset_index < 0 || fusion_dataset_index >= static_cast<int>(session_.inspection_datasets.size())) {
              setStatus(QStringLiteral("Fusion finished but inspection dataset is gone"));
              emit fusionFinished(false,
                                  QStringLiteral("Target dataset no longer exists"));
              return;
            }
            target_ds = &session_.inspection_datasets[static_cast<std::size_t>(fusion_dataset_index)];
          } else {
            if (fusion_dataset_index < 0 ||
                fusion_dataset_index >=
                    static_cast<int>(session_.calibration_datasets.size())) {
              setStatus(QStringLiteral("Fusion finished but target dataset is gone"));
              emit fusionFinished(false,
                                  QStringLiteral("Target dataset no longer exists"));
              return;
            }
            target_ds = &session_.calibration_datasets[static_cast<std::size_t>(
                fusion_dataset_index)];
          }
          if (!fusion_recording_id.empty()) {
            auto recording = std::find_if(session_.recordings.begin(), session_.recordings.end(),
                [&](const clc::RecordingEntry& value) { return value.id == fusion_recording_id; });
            if (recording == session_.recordings.end() || result.cloud.points.empty() ||
                result.scan_poses.size() != recording->pcd_paths.size()) {
              setStatus(QStringLiteral("Fusion returned incomplete recording poses"));
              emit fusionFinished(false, status_message_);
              return;
            }
            std::vector<clc::Mat4d> poses;
            poses.reserve(result.scan_poses.size());
            for (const auto& pose : result.scan_poses) {
              if (!pose.matrix().allFinite()) {
                setStatus(QStringLiteral("Fusion returned an invalid scan pose"));
                emit fusionFinished(false, status_message_);
                return;
              }
              poses.push_back(clc::mat4dFromColumnMajor(pose.matrix().data()));
            }
            auto cloud = std::make_shared<glim_cloud_fusion::DensePointCloud>(result.cloud);
            clc::equalize_dense_cloud_intensities(*cloud);
            std::string path;
            if (!session_directory_.isEmpty()) {
              const auto artifact_id = fusion_recording_id + "-" + QUuid::createUuid().toString(QUuid::WithoutBraces).toStdString();
              path = QFileInfo(defaultFusedCloudPathInSession(session_directory_, artifact_id, false))
                         .absoluteFilePath().toStdString();
              std::string error;
              if (!clc::save_dense_pcd(path, *cloud, error)) {
                setStatus(QString::fromStdString(error));
                emit fusionFinished(false, status_message_);
                return;
              }
            }
            if (viewer_recording_id_ == fusion_recording_id) linked_frustum_images_.clear();
            recording->scan_poses = std::move(poses);
            recording->fused_cloud_path = path;
            recording->fusion_complete = true;
            recording_cloud_cache_[fusion_recording_id] = std::move(cloud);
            for (auto& dataset : session_.calibration_datasets) {
              if (dataset.recording_id == fusion_recording_id) {
                dataset.fusion_complete = true;
                dataset.fused_cloud_path = path;
              }
            }
            emit calibrationDatasetsChanged();
            loadActiveDatasetCloudToViewer();
            setStatus(QStringLiteral("Fusion complete"));
            emit fusionFinished(true, QStringLiteral("Fusion complete"));
            return;
          }
          fused_cloud_ = result.cloud;
          if (!result.scan_poses.empty()) {
            clc::transform_dense_cloud_from_world(
                fused_cloud_,
                clc::mat4dFromColumnMajor(result.scan_poses.front().matrix().data()));
          }
          clc::equalize_dense_cloud_intensities(fused_cloud_);
          fused_cloud_dataset_index_ = fusion_dataset_index;
          fused_cloud_is_inspection_ = fusion_is_inspection;
          if (!fusion_is_inspection) {
            calibration_fused_cloud_memory_cache_[fusion_dataset_index] = fused_cloud_;
          } else {
            inspection_fused_cloud_memory_cache_[fusion_dataset_index] = fused_cloud_;
          }
          auto &ds = *target_ds;
          ds.fusion_complete = true;
          qCInfo(lcClcDataset).noquote()
              << QStringLiteral("fusion complete dataset[%1] id=%2 points=%3 "
                                "inspection=%4")
                     .arg(fusion_dataset_index)
                     .arg(QString::fromStdString(fusion_dataset_id))
                     .arg(static_cast<qulonglong>(result.cloud.points.size()))
                     .arg(fusion_is_inspection);
          if (!session_directory_.isEmpty() && !fusion_dataset_id.empty()) {
            const QString fused_path = defaultFusedCloudPathInSession(
                session_directory_, fusion_dataset_id, fusion_is_inspection);
            const QString fused_abs = QFileInfo(fused_path).absoluteFilePath();
            std::string save_err;
            if (clc::save_dense_pcd(fused_abs.toStdString(), fused_cloud_, save_err)) {
              ds.fused_cloud_path = fused_abs.toStdString();
            }
          }
          setPointCount(static_cast<int>(result.cloud.points.size()));
          emit calibrationDatasetsChanged();
          setStatus(QStringLiteral("Fusion complete"));
          uploadFusedCloudToViewer();
          refreshViewerAnnotationState();
          emit fusionFinished(true, QStringLiteral("Fusion complete"));
        },
        Qt::QueuedConnection);
    } catch (const std::exception& exception) {
      const QString message = QString::fromUtf8(exception.what());
      QMetaObject::invokeMethod(this, [this, message]() {
        setWorkerRunning(false);
        setStatus(QStringLiteral("Fusion failed: %1").arg(message));
        emit fusionFinished(false, status_message_);
      }, Qt::QueuedConnection);
    } catch (...) {
      QMetaObject::invokeMethod(this, [this]() {
        setWorkerRunning(false);
        setStatus(QStringLiteral("Fusion failed unexpectedly"));
        emit fusionFinished(false, status_message_);
      }, Qt::QueuedConnection);
    }
  });
}

/// Run NID / visual-lidar calibration on a background thread.
void AppController::runAlignment() {
  if (worker_running_) {
    return;
  }
  if (session_.camera.intrinsics.empty()) {
    setStatus(QStringLiteral("Load camera intrinsics before alignment"));
    return;
  }
  bool any_ready = false;
  for (int i = 0; i < static_cast<int>(session_.calibration_datasets.size()); ++i) {
    if (calibrationDatasetHasUsableCloud(i)) {
      any_ready = true;
      break;
    }
  }
  if (!any_ready) {
    setStatus(QStringLiteral("No ready calibration datasets (fuse multi-scan "
                             "sets or complete initial alignment)"));
    return;
  }
  clc::AlignmentInput input;
  std::string build_err;
  if (!buildAlignmentInput(input, build_err)) {
    qCWarning(lcClcOptimization).noquote()
        << QStringLiteral("alignment input build failed: %1")
               .arg(QString::fromStdString(build_err));
    setStatus(QString::fromStdString(build_err));
    emit alignmentFinished(false, QString::fromStdString(build_err));
    return;
  }
  qCInfo(lcClcOptimization) << "starting NID alignment worker";
  worker_cancel_requested_ = false;
  setWorkerRunning(true);
  setStatus(QStringLiteral("Alignment running..."));
  session_.extrinsic_available = true;
  refreshViewerAnnotationState();
  joinWorker();
  worker_ = std::make_unique<std::thread>([this, input = std::move(input)]() {
    const auto is_cancelled = [this]() { return worker_cancel_requested_.load(); };

    const auto result = clc::run_alignment(
        input,
        [this](const vlcal::CalibrationProgress &p) {
          QMetaObject::invokeMethod(
              this,
              [this, p]() {
                session_.T_camera_lidar =
                    clc::mat4dFromColumnMajor(p.T_camera_lidar.matrix().data());
                applySessionToViewer();
                reprojectViewerCameraRgb();
                setStatus(QStringLiteral("cost=%1 outer=%2 inner=%3")
                              .arg(p.cost, 0, 'g', 6)
                              .arg(p.outer_iteration)
                              .arg(p.inner_iteration));
              },
              Qt::QueuedConnection);
        },
        is_cancelled);

    QMetaObject::invokeMethod(
        this,
        [this, result]() {
          setWorkerRunning(false);
          refreshViewerAnnotationState();
          if (result.error == vlcal::CalibrationError::Cancelled) {
            setStatus(QStringLiteral("Alignment cancelled"));
            emit alignmentFinished(false, QStringLiteral("Alignment cancelled"));
            return;
          }
          if (result.error != vlcal::CalibrationError::Ok) {
            setStatus(QString::fromStdString(result.message));
            emit alignmentFinished(false,
                                   QString::fromStdString(result.message));
            return;
          }
          session_.T_camera_lidar =
              clc::mat4dFromColumnMajor(result.T_camera_lidar.matrix().data());
          session_.extrinsic_available = true;
          applySessionToViewer();
          refreshViewerAnnotationState();
          reprojectViewerCameraRgb();
          setStatus(QStringLiteral("Alignment complete"));
          emit alignmentFinished(true, QStringLiteral("Alignment complete"));
        },
        Qt::QueuedConnection);
  });
}
