/*********************************************************************
 * @file  h5fileinfo.cpp
 *
 * @brief implementation file of HydroData main class and helper class \
 * H5FileInfo.
 *********************************************************************/
#include <H5Cpp.h>
#include <hdf5.h>

#include <seastack/hydro_io/h5_reader.h>
#include <filesystem>  // std::filesystem::absolute
#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>
#include <seastack/infra/logging.h>
#include <seastack/core/math_constants.h>  // M_PI (portable)

namespace seastack::hydro_io {

namespace {

void TrimTrailingNullsAndAsciiSpace(std::string* s) {
    while (!s->empty()) {
        const unsigned char c = static_cast<unsigned char>(s->back());
        if (c == '\0' || c == ' ' || c == '\t') {
            s->pop_back();
        } else {
            break;
        }
    }
    while (!s->empty()) {
        const unsigned char c = static_cast<unsigned char>(s->front());
        if (c == ' ' || c == '\t') {
            s->erase(s->begin());
        } else {
            break;
        }
    }
}

bool EqualsIgnoreCaseAscii(std::string_view a, std::string_view b) {
    if (a.size() != b.size()) {
        return false;
    }
    for (size_t i = 0; i < a.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(a[i])) !=
            std::tolower(static_cast<unsigned char>(b[i]))) {
            return false;
        }
    }
    return true;
}

void ValidateSimulationParameters(const seastack::hydro::HydroData& data, const std::string& h5_path) {
    const auto& sim = data.GetSimulationInfo();
    if (!(sim.rho > 0.0) || std::isnan(sim.rho) || std::isinf(sim.rho)) {
        throw std::runtime_error(
            "HDF5 simulation_parameters: rho is missing or invalid (must be finite and > 0). "
            "Check dataset type and path in '" +
            h5_path + "'.");
    }
    if (!(sim.g > 0.0) || std::isnan(sim.g) || std::isinf(sim.g)) {
        throw std::runtime_error(
            "HDF5 simulation_parameters: g is missing or invalid (must be finite and > 0). "
            "Check dataset type and path in '" +
            h5_path + "'.");
    }
    const double wd = sim.water_depth;
    if (std::isnan(wd) || wd < 0.0) {
        throw std::runtime_error(
            "HDF5 simulation_parameters: water_depth is invalid (NaN or negative). "
            "Check dataset in '" +
            h5_path + "'.");
    }
}

H5::DataSet OpenDataset(H5::H5File& file, const std::string& name) {
    try {
        return file.openDataSet(name);
    } catch (const H5::Exception& error) {
        throw std::runtime_error("Cannot open HDF5 dataset '" + name + "': " + error.getDetailMsg());
    }
}

void RequireShape(bool valid, const std::string& name, const std::string& expected) {
    if (!valid) {
        throw std::runtime_error("Invalid HDF5 dataset '" + name + "': expected " + expected);
    }
}

void CheckTimeGrid(const Eigen::VectorXd& times, const std::string& name) {
    if (!times.allFinite() || !(times.tail(times.size() - 1).array() >
                                times.head(times.size() - 1).array()).all()) {
        throw std::runtime_error("Expected finite, increasing times in '" + name + "'");
    }
}

std::array<hsize_t, 3> ReadDimensions(const H5::DataSet& dataset, const std::string& name, int max_rank) {
    const auto space = dataset.getSpace();
    const int rank = space.getSimpleExtentNdims();
    if (rank < 0 || rank > max_rank || space.getSimpleExtentType() == H5S_NULL) {
        throw std::runtime_error("Unexpected HDF5 dataspace rank for '" + name + "'");
    }
    std::array<hsize_t, 3> dims{1, 1, 1};
    space.getSimpleExtentDims(dims.data());
    hsize_t count = 1;
    for (auto dim : dims) {
        if (dim == 0 || dim > std::vector<double>().max_size() / count) {
            throw std::runtime_error("Empty or oversized HDF5 dataset '" + name + "'");
        }
        count *= dim;
    }
    return dims;
}

void ReadNumericDatasetToDoubleBuffer(H5::DataSet& dataset,
                                      const std::string& data_name,
                                      hsize_t n_elem,
                                      std::vector<double>& buf) {
    H5::DataType datatype   = dataset.getDataType();
    const H5T_class_t tclass = H5Tget_class(datatype.getId());
    if (tclass != H5T_FLOAT && tclass != H5T_INTEGER) {
        throw std::runtime_error(
            "HDF5 dataset '" + data_name +
            "': expected floating-point or integer elements (H5T_FLOAT / H5T_INTEGER), got another type.");
    }
    buf.resize(n_elem);
    dataset.read(buf.data(), H5::PredType::NATIVE_DOUBLE);
}

void ParseStringScalarToDouble(const std::string& raw, double& var, const std::string& data_name) {
    std::string str = raw;
    TrimTrailingNullsAndAsciiSpace(&str);
    if (EqualsIgnoreCaseAscii(str, "infinite")) {
        var = std::numeric_limits<double>::infinity();
        return;
    }
    try {
        size_t idx = 0;
        const double v = std::stod(str, &idx);
        while (idx < str.size() &&
               std::isspace(static_cast<unsigned char>(str[idx]))) {
            ++idx;
        }
        if (idx != str.size()) {
            throw std::invalid_argument("trailing characters");
        }
        var = v;
    } catch (const std::exception&) {
        throw std::runtime_error("Invalid numeric string in dataset '" + data_name + "': " + str);
    }
}

/// True if `data_name` links to an object in `file`. Uses H5Lexists so a missing
/// optional dataset does not trigger HDF5-DIAG output on stderr.
bool OptionalDatasetExists(H5::H5File& file, const std::string& data_name, const std::string& h5_path) {
    const htri_t link = H5Lexists(file.getId(), data_name.c_str(), H5P_DEFAULT);
    if (link < 0) {
        LOG_WARNING("HDF5 H5Lexists failed for " << data_name << " in '" << h5_path
                                                 << "'; treating it as absent.");
        H5Eclear2(H5E_DEFAULT);
        return false;
    }
    return link > 0;
}

/// Number of consecutive BEMIO body groups body1, body2, ... in an open file.
int CountBodyGroups(const H5::H5File& file) {
    int count = 0;
    while (file.nameExists("body" + std::to_string(count + 1))) ++count;
    return count;
}

std::string OpenFailureMessage(const std::string& h5_path, const H5::Exception& e) {
    std::ostringstream oss;
    oss << "Unable to open/read HDF5 hydro data file: " << h5_path << "\n";
    oss << "HDF5 error: " << e.getDetailMsg() << "\n";
#ifdef _WIN32
    oss << "This often indicates the file is locked by another application (e.g., HDFView) on Windows.\n";
    oss << "Close any viewers or set HDF5_USE_FILE_LOCKING to FALSE (or BEST_EFFORT) and retry.\n";
    oss << "PowerShell example: $env:HDF5_USE_FILE_LOCKING = \"FALSE\"\n";
#else
    oss << "Ensure the file is not in use by another process and is readable.\n";
#endif
    return oss.str();
}

}  // namespace

int CountBemBodies(const std::string& h5_path) {
    try {
        const H5::H5File file(h5_path, H5F_ACC_RDONLY);
        return CountBodyGroups(file);
    } catch (const H5::Exception& e) {
        throw std::runtime_error(OpenFailureMessage(h5_path, e));
    }
}

H5FileInfo::H5FileInfo(std::string file, int num_bod) {
    h5_file_name_ = file;
    num_bodies_   = num_bod;
    seastack::infra::debug::LogDebug(std::string("Searching for file: ") + file);
    if (std::filesystem::exists(file)) {
        seastack::infra::debug::LogDebug(std::string("Found file at: ") + std::filesystem::absolute(file).string());
    } else {
        seastack::infra::cli::LogWarning(std::string("H5 file does not exist, absolute file location: ") + std::filesystem::absolute(file).string());
    }
}

seastack::hydro::HydroData H5FileInfo::ReadH5Data() {
    try {
        H5::H5File userH5File(h5_file_name_, H5F_ACC_RDONLY);
        seastack::hydro::HydroData data_to_init;
        if (num_bodies_ < 0) throw std::runtime_error("Negative hydrodynamic body count");
        data_to_init.resize(num_bodies_);

    // simparams first
    data_to_init.sim_data_.h5_file_name = h5_file_name_;
    InitScalar(userH5File, "simulation_parameters/rho", data_to_init.sim_data_.rho);
    InitScalar(userH5File, "simulation_parameters/g", data_to_init.sim_data_.g);
    InitScalar(userH5File, "simulation_parameters/water_depth", data_to_init.sim_data_.water_depth);
    double rho = data_to_init.sim_data_.rho;
    double g   = data_to_init.sim_data_.g;

    // Wave heading angles (optional -- not all H5 files have multi-heading data).
    // BEMIO convention stores directions in degrees; convert to radians for
    // internal use (wave components use radians throughout).
    // Use H5Lexists before openDataSet so missing wave_dir does not trigger HDF5-DIAG on stderr.
    constexpr char kWaveDirDataset[] = "simulation_parameters/wave_dir";
    const htri_t wave_dir_link       = H5Lexists(userH5File.getId(), kWaveDirDataset, H5P_DEFAULT);
    if (wave_dir_link > 0) {
        Init1D(userH5File, kWaveDirDataset, data_to_init.sim_data_.wave_directions);
        data_to_init.sim_data_.wave_directions *= M_PI / 180.0;
    } else {
        if (wave_dir_link < 0) {
            LOG_WARNING("HDF5 H5Lexists failed for " << kWaveDirDataset << " in '" << h5_file_name_
                                                     << "'; treating wave_dir as absent.");
            H5Eclear2(H5E_DEFAULT);
        }
        data_to_init.sim_data_.wave_directions.resize(0);
    }

    ValidateSimulationParameters(data_to_init, h5_file_name_);

    // The stored column blocks span every body<N> group in the file, even when
    // a direct caller requests fewer bodies. YAML setup requires the full set.
    const int file_bodies = CountBodyGroups(userH5File);
    const Eigen::Index coupled_dofs = 6 * static_cast<Eigen::Index>(file_bodies);

    // for each body things
    for (int i = 0; i < num_bodies_; i++) {
        data_to_init.body_data_[i].body_name = "body" + std::to_string(i + 1);
        std::string bodyName                 = data_to_init.body_data_[i].body_name;
        data_to_init.body_data_[i].body_num  = i;

        // BEMIO block indices are one-based; older files omit these fields.
        for (const auto& [field, expected] : {std::pair{"body_number", i + 1},
                std::pair{"dof_start", 6 * i + 1}, std::pair{"dof_end", 6 * i + 6}}) {
            const std::string path = bodyName + "/properties/" + field;
            if (OptionalDatasetExists(userH5File, path, h5_file_name_)) {
                double value;
                InitScalar(userH5File, path, value);
                RequireShape(value == expected, path, std::to_string(expected) + " for " + bodyName);
            }
        }

        InitScalar(userH5File, bodyName + "/properties/disp_vol", data_to_init.body_data_[i].disp_vol);
        Init1D(userH5File, bodyName + "/hydro_coeffs/radiation_damping/impulse_response_fun/t",
               data_to_init.body_data_[i].rirf_time_vector);
        auto& body = data_to_init.body_data_[i];
        RequireShape(body.rirf_time_vector.size() >= 2,
                     bodyName + "/hydro_coeffs/radiation_damping/impulse_response_fun/t",
                     "at least two radiation time samples");
        CheckTimeGrid(body.rirf_time_vector, bodyName + "/hydro_coeffs/radiation_damping/impulse_response_fun/t");
        data_to_init.body_data_[i].rirf_timestep =
            data_to_init.body_data_[i].rirf_time_vector[1] - data_to_init.body_data_[i].rirf_time_vector[0];

        Init1D(userH5File, bodyName + "/properties/cg", data_to_init.body_data_[i].cg);
        Init1D(userH5File, bodyName + "/properties/cb", data_to_init.body_data_[i].cb);
        Init2D(userH5File, bodyName + "/hydro_coeffs/linear_restoring_stiffness",
               data_to_init.body_data_[i].lin_matrix);
        Init2D(userH5File, bodyName + "/hydro_coeffs/added_mass/inf_freq", data_to_init.body_data_[i].inf_added_mass);
        data_to_init.body_data_[i].inf_added_mass *= rho;
        Init3D(userH5File, bodyName + "/hydro_coeffs/radiation_damping/impulse_response_fun/K",
               data_to_init.body_data_[i].rirf_matrix);
        RequireShape(body.cg.size() == 3, bodyName + "/properties/cg", "three coordinates");
        RequireShape(body.cb.size() == 3, bodyName + "/properties/cb", "three coordinates");
        RequireShape(body.lin_matrix.rows() == 6 && body.lin_matrix.cols() == 6,
                     bodyName + "/hydro_coeffs/linear_restoring_stiffness", "6 x 6");
        RequireShape(body.inf_added_mass.rows() == 6 &&
                     (body.inf_added_mass.cols() == 6 || body.inf_added_mass.cols() == coupled_dofs),
                     bodyName + "/hydro_coeffs/added_mass/inf_freq", "6 x 6 or 6 x (6 * body count)");
        RequireShape(body.rirf_matrix.dimension(0) == 6 && body.rirf_matrix.dimension(1) == coupled_dofs &&
                     body.rirf_matrix.dimension(2) == body.rirf_time_vector.size(),
                     bodyName + "/hydro_coeffs/radiation_damping/impulse_response_fun/K",
                     "6 x (6 * body count) x radiation time samples");

        // Frequency-domain radiation coefficients (optional; used only by the
        // constant-coefficient radiation method). Stored raw, as in BEMIO:
        // A/rho and B/(rho*w). HydroData getters apply the scaling.
        const std::string added_mass_all_name = bodyName + "/hydro_coeffs/added_mass/all";
        if (OptionalDatasetExists(userH5File, added_mass_all_name, h5_file_name_)) {
            Init3D(userH5File, added_mass_all_name, data_to_init.body_data_[i].added_mass_all);
        }
        const std::string radiation_damping_all_name = bodyName + "/hydro_coeffs/radiation_damping/all";
        if (OptionalDatasetExists(userH5File, radiation_damping_all_name, h5_file_name_)) {
            Init3D(userH5File, radiation_damping_all_name, data_to_init.body_data_[i].radiation_damping_all);
        }

        Init1D(userH5File, "simulation_parameters/w", data_to_init.reg_wave_data_[i].freq_list);
        Init3D(userH5File, bodyName + "/hydro_coeffs/excitation/mag",
               data_to_init.reg_wave_data_[i].excitation_mag_matrix);
        data_to_init.reg_wave_data_[i].excitation_mag_matrix =
            data_to_init.reg_wave_data_[i].excitation_mag_matrix *
            data_to_init.reg_wave_data_[i].excitation_mag_matrix.constant(rho * g);
        Init3D(userH5File, bodyName + "/hydro_coeffs/excitation/phase",
               data_to_init.reg_wave_data_[i].excitation_phase_matrix);
        const auto& regular = data_to_init.reg_wave_data_[i];
        const auto& mag = regular.excitation_mag_matrix;
        const auto headings = data_to_init.sim_data_.wave_directions.size();
        RequireShape(mag.dimension(0) == 6 && (headings == 0 || mag.dimension(1) == headings) &&
                     mag.dimension(2) == regular.freq_list.size(), bodyName + "/hydro_coeffs/excitation/mag",
                     "6 x headings x frequencies");
        RequireShape(regular.excitation_phase_matrix.dimensions() == mag.dimensions(),
                     bodyName + "/hydro_coeffs/excitation/phase", "same dimensions as excitation/mag");

        Init1D(userH5File, bodyName + "/hydro_coeffs/excitation/impulse_response_fun/t",
               data_to_init.irreg_wave_data_[i].excitation_irf_time);
        Eigen::Tensor<double, 3> temp;
        Init3D(userH5File, bodyName + "/hydro_coeffs/excitation/impulse_response_fun/f", temp);
        const auto& times = data_to_init.irreg_wave_data_[i].excitation_irf_time;
        CheckTimeGrid(times, bodyName + "/hydro_coeffs/excitation/impulse_response_fun/t");
        RequireShape(temp.dimension(0) == 6 && temp.dimension(2) == times.size(),
                     bodyName + "/hydro_coeffs/excitation/impulse_response_fun/f",
                     "6 x headings x excitation time samples");
        data_to_init.irreg_wave_data_[i].excitation_irf_matrix = SqueezeMid(temp);
        data_to_init.irreg_wave_data_[i].excitation_irf_matrix *= rho * g;
        // f is stored as (dof, heading, time); keep every heading.
        auto& irf_by_heading = data_to_init.irreg_wave_data_[i].excitation_irf_by_heading;
        irf_by_heading.assign(static_cast<std::size_t>(temp.dimension(1)),
                              Eigen::MatrixXd(temp.dimension(0), temp.dimension(2)));
        for (Eigen::Index h = 0; h < temp.dimension(1); ++h) {
            for (Eigen::Index dof = 0; dof < temp.dimension(0); ++dof) {
                for (Eigen::Index s = 0; s < temp.dimension(2); ++s) {
                    irf_by_heading[h](dof, s) = temp(dof, h, s) * (rho * g);
                }
            }
        }
    }

        userH5File.close();

        return data_to_init;
    } catch (const H5::Exception& e) {
        throw std::runtime_error(OpenFailureMessage(h5_file_name_, e));
    } catch (const std::runtime_error& e) {
        throw std::runtime_error(h5_file_name_ + ": " + e.what());
    }
}

// squeezes the middle dimension of 1 out
Eigen::MatrixXd H5FileInfo::SqueezeMid(Eigen::Tensor<double, 3>& to_be_squeezed) {
    if (to_be_squeezed.dimension(1) == 0) {
        throw std::runtime_error(
            "SqueezeMid: middle dimension of tensor is zero; expected >= 1");
    }
    const Eigen::Index dof = to_be_squeezed.dimension(0);
    const Eigen::Index size = to_be_squeezed.dimension(2);
    Eigen::MatrixXd squeezed(dof, size);
    for (Eigen::Index i = 0; i < dof; i++) {
        for (Eigen::Index j = 0; j < size; j++) {
            // squeeze 6x1x1000 or whatever into 6x1000 matrix
            squeezed(i, j) = to_be_squeezed(i, 0, j);
        }
    }
    return squeezed;
}

void H5FileInfo::InitScalar(H5::H5File& file, std::string data_name, double& var) {
    H5::DataSet dataset   = OpenDataset(file, data_name);
    if (dataset.getSpace().getSimpleExtentNpoints() != 1) {
        throw std::runtime_error("Expected one scalar value in dataset '" + data_name + "'");
    }
    H5::DataType datatype = dataset.getDataType();
    const hid_t tid       = datatype.getId();
    const H5T_class_t tclass = H5Tget_class(tid);

    if (tclass == H5T_FLOAT || tclass == H5T_INTEGER) {
        dataset.read(&var, H5::PredType::NATIVE_DOUBLE);
    } else if (tclass == H5T_STRING) {
        std::string text;
        dataset.read(text, dataset.getStrType());
        ParseStringScalarToDouble(text, var, data_name);
    } else {
        throw std::runtime_error("Unsupported scalar type in HDF5 dataset '" + data_name + "'");
    }

    dataset.close();
}

void H5FileInfo::Init1D(H5::H5File& file, std::string data_name, Eigen::VectorXd& var) {
    auto dataset = OpenDataset(file, data_name);
    const auto dims = ReadDimensions(dataset, data_name, 2);
    if (dims[0] != 1 && dims[1] != 1) {
        throw std::runtime_error("Expected a row or column vector in dataset '" + data_name + "'");
    }
    const hsize_t n_elem = dims[0] * dims[1];
    std::vector<double> buf;
    ReadNumericDatasetToDoubleBuffer(dataset, data_name, n_elem, buf);
    var.resize(static_cast<Eigen::Index>(n_elem));
    for (Eigen::Index i = 0; i < static_cast<Eigen::Index>(n_elem); i++) {
        var[i] = buf[static_cast<size_t>(i)];
    }
    dataset.close();
}

void H5FileInfo::Init2D(H5::H5File& file, std::string data_name, Eigen::MatrixXd& var) {
    auto dataset = OpenDataset(file, data_name);
    const auto dims = ReadDimensions(dataset, data_name, 2);
    hsize_t n_elem = dims[0] * dims[1];
    std::vector<double> buf;
    ReadNumericDatasetToDoubleBuffer(dataset, data_name, n_elem, buf);
    var.resize(dims[0], dims[1]);
    for (Eigen::Index i = 0; i < static_cast<Eigen::Index>(dims[0]); i++) {
        for (Eigen::Index j = 0; j < static_cast<Eigen::Index>(dims[1]); j++) {
            var(i, j) = buf[static_cast<hsize_t>(i) * dims[1] + static_cast<hsize_t>(j)];
        }
    }
    dataset.close();
}

void H5FileInfo::Init3D(H5::H5File& file, std::string data_name, Eigen::Tensor<double, 3>& var) {
    auto dataset = OpenDataset(file, data_name);
    const auto dims = ReadDimensions(dataset, data_name, 3);
    hsize_t n_elem = dims[0] * dims[1] * dims[2];
    std::vector<double> buf;
    ReadNumericDatasetToDoubleBuffer(dataset, data_name, n_elem, buf);
    var.resize(static_cast<Eigen::Index>(dims[0]), static_cast<Eigen::Index>(dims[1]), static_cast<Eigen::Index>(dims[2]));
    for (Eigen::Index i = 0; i < static_cast<Eigen::Index>(dims[0]); i++) {
        for (Eigen::Index j = 0; j < static_cast<Eigen::Index>(dims[1]); j++) {
            for (Eigen::Index k = 0; k < static_cast<Eigen::Index>(dims[2]); k++) {
                hsize_t index = static_cast<hsize_t>(k) + dims[2] * (static_cast<hsize_t>(j) + static_cast<hsize_t>(i) * dims[1]);
                var(i, j, k)  = buf[index];
            }
        }
    }
    dataset.close();
}

H5FileInfo::~H5FileInfo() {}

}  // namespace seastack::hydro_io
