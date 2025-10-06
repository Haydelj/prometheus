#include "camera.hpp"

Camera::Camera(glm::uvec2 sensor_res, glm::vec2 sensor_size, float focal_length, float aperture_stops) :
	res(sensor_res), sensor_size(sensor_size), _focal_length(focal_length), aperture(aperture_stops)
{
	sensor_response_buffer.resize(sensor_res.x * sensor_res.y);
	albedo_buffer.resize(sensor_res.x * sensor_res.y);

	set_aperature(aperture_stops);
	set_focal_length(focal_length);
	look_at({ 0.0, 0.0, 0.0 }, { 0.0, 0.0, -1.0 }, { 0.0, 1.0, 0.0 });

	_device = oidnNewDevice(OIDN_DEVICE_TYPE_DEFAULT);
	oidnCommitDevice(_device);

	_filter = oidnNewFilter(_device, "RT");

	float lambda_pdf_total = 0.0f;
	for(uint i = 0; i < 391; ++i)
	{
		uint lambda = i + 390;
		float pdf = d65[lambda];
		_lambda_cdf.push_back(lambda_pdf_total);
		_lambda_pdf.push_back(pdf);
		lambda_pdf_total += pdf;
	}

	for(uint i = 0; i < _lambda_cdf.size(); ++i)
	{
		_lambda_cdf[i] /= lambda_pdf_total;
		_lambda_pdf[i] /= lambda_pdf_total;
		_lambda_pdf[i] *= _lambda_pdf.size();
	}

	printf("%f\n", lambda_pdf_total);
}

void Camera::look_at(const glm::vec3& position, const glm::vec3& target, const glm::vec3& up)
{
	this->_position = position;
	glm::vec3 direction = target - position;
	_z = -glm::normalize(direction);
	_x = glm::normalize(glm::cross(up, _z));
	_y = glm::cross(_z, _x);
	this->_focal_depth = glm::length(direction);
	_inv_focal_depth = 1.0f / _focal_depth;
}

void Camera::set_focal_length(float focal_length)
{
	_focal_length = focal_length;
	_effective_aperture_size = glm::vec2(0.001f * 0.5f) * _focal_length / aperture;
	_focal_plane_size.y = (sensor_size.y / 2.0f) / _focal_length;
	_focal_plane_size.x = _focal_plane_size.y * float(sensor_size.x) / float(sensor_size.y);
}

void Camera::set_aperature(float aperture)
{
	this->aperture = aperture;
	_effective_aperture_size = glm::vec2(0.001f * 0.5f) * _focal_length / aperture;
}


Ray Camera::generate_ray(const glm::uvec2& pixel_pos, RandomNumberGenerator* rng, bool sample_pxiel, bool sample_aperature)
{

	glm::vec2 uv = (glm::vec2(pixel_pos) + (rng && sample_pxiel ? rng->randv2() : glm::vec2(0.5f))) / glm::vec2(res) * glm::vec2(2.0f) - glm::vec2(1.0f);
	uv *= glm::vec2(1.0f, -1.0f) * _focal_plane_size;

	glm::vec2 appurature_sample = (rng && sample_aperature ? rng->sample_circle() * _effective_aperture_size : glm::vec2(0.0f));
	glm::vec3 appurature_offset = _x * appurature_sample.x + _y * appurature_sample.y;

	Ray ray;
	ray.o = _position + appurature_offset;
	ray.d = (_x * uv.x + _y * uv.y - _z) - appurature_offset * _inv_focal_depth;

	return ray;
}

uint Camera::generate_lambda(RandomNumberGenerator& rng)
{
	uint lambda = rng.randi() % 390;
	return lambda + 390;
}

uint Camera::generate_lambda(RandomNumberGenerator& rng, float& weight)
{
	uint lambda = rng.sample_cdf(_lambda_cdf);
	weight = 1.0f / _lambda_pdf[lambda];
	return lambda + 390;
}

void Camera::denoise_sensor()
{
	oidnSetFilter1b(_filter, "hdr", true); // image is HDR
	oidnSetSharedFilterImage(_filter, "color", sensor_response_buffer.data(), OIDN_FORMAT_FLOAT3, res.x, res.y, 0, 0, 0);
	//oidnSetSharedFilterImage(_filter, "albedo", albedo_buffer.data(), OIDN_FORMAT_FLOAT3, res.x, res.y, 0, 0, 0); // optional
	//oidnSetSharedFilterImage(_filter, "normal", normals, OIDN_FORMAT_FLOAT3, sensor_res.x, sensor_res.y, 0, 0, 0); // optional
	oidnSetSharedFilterImage(_filter, "output", sensor_response_buffer.data(), OIDN_FORMAT_FLOAT3, res.x, res.y, 0, 0, 0);
	oidnCommitFilter(_filter);
	oidnExecuteFilter(_filter);
}

glm::vec3 Camera::sensor_response(float randiance, uint lambda)
{
	if(lambda == 0) return glm::vec3(0.95047, 1.00000, 1.08883) * randiance;
	return randiance * cie_xyz_bar[lambda];
}

glm::vec3 Camera::sensor_response(const glm::vec3& rgb)
{
	return rgb_to_xyz(rgb);
}

glm::vec3 Camera::tonemap(const glm::vec3& rgb)
{
	//gamma correction only
	//return linear_to_gamma(clamp(rgb, 0.0f, 1.0f));
	
	//filmic tonemap
	glm::vec3 out = rgb * exp;
	//glm::vec3 out = rgb * iso * shutter / (aperture * aperture) * 10.0f;
	out = glm::max(glm::vec3(0.0f), out * 0.82f - glm::vec3(0.004f));
	out = (out * (6.2f * out + 0.5f)) / (out * (6.2f * out + 1.7f) + 0.06f);
	out = clamp(out, 0.0f, 1.0f);
	return out;
}

void Camera::copy_pixel(uint index, uint8_t* target)
{
	glm::vec3 out = sensor_response_buffer[index];
	out = tonemap(xyz_to_rgb(out));
	target[0] = (uint8_t)(out[0] * 255.0f + 0.5f);
	target[1] = (uint8_t)(out[1] * 255.0f + 0.5f);
	target[2] = (uint8_t)(out[2] * 255.0f + 0.5f);
	target[3] = (uint8_t)(1.0f * 255.0f + 0.5f);
}

void Camera::copy_pixel(uint x, uint y, uint8_t* target)
{
	uint index = (y * res.x + x);
	copy_pixel(index, target);
}

void Camera::copy_frame_buffer(uint8_t* target)
{
	for(uint i = 0; i < sensor_response_buffer.size(); ++i)
		copy_pixel(i, &target[i * 4]);
}

void Camera::save_frame_buffer(std::string file_name)
{
	bool big_endian = false;

	tinydngwriter::DNGImage dng_image;
	dng_image.SetBigEndian(big_endian);

	uint8_t dng_version[4] = { 1, 4, 0, 0 };
	dng_image.SetTagByte(tinydngwriter::TIFFTAG_DNG_VERSION, dng_version, 4);
	dng_image.SetImageDescription("Path Traced Image");
	const char* camera_model = "Prometheus Virtual Camera";
	dng_image.SetTagString(tinydngwriter::TIFFTAG_UNIQUE_CAMERA_MODEL, camera_model);
	double focal_length = _focal_length;
	dng_image.SetTagRational(37386, &focal_length, 1);

	dng_image.SetSubfileType(false, false, false);
	dng_image.SetImageWidth(res.x);
	dng_image.SetImageLength(res.y);
	dng_image.SetRowsPerStrip(res.y);

	// SetSamplesPerPixel must be called before SetBitsPerSample()
	dng_image.SetSamplesPerPixel(3);
	uint16_t bps[3] = { 16, 16, 16 };
	dng_image.SetBitsPerSample(3, bps);

	dng_image.SetPlanarConfig(tinydngwriter::PLANARCONFIG_CONTIG);
	dng_image.SetCompression(tinydngwriter::COMPRESSION_NONE);
	dng_image.SetPhotometric(tinydngwriter::PHOTOMETRIC_LINEARRAW);

	dng_image.SetOrientation(1);
	dng_image.SetXResolution(1.0);
	dng_image.SetYResolution(1.0);
	dng_image.SetResolutionUnit(tinydngwriter::RESUNIT_NONE);

	//camera calibration matrices
	uint16_t d65_exif = 21, a_exif = 17, unknown = 0;
	double color_matrix1[9] = { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
	double camera_calibration1[9] = { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
	double color_matrix2[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
	double camera_calibration2[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};

	dng_image.SetTagShort(tinydngwriter::TIFFTAG_CALIBRATION_ILLUMINANT1, &a_exif, 1);
	dng_image.SetTagSrational(tinydngwriter::TIFFTAG_COLOR_MATRIX1, color_matrix1, 9);
	dng_image.SetTagSrational(tinydngwriter::TIFFTAG_CAMERA_CALIBRATION1, camera_calibration1, 9);
	dng_image.SetTagShort(tinydngwriter::TIFFTAG_CALIBRATION_ILLUMINANT2, &d65_exif, 1);
	dng_image.SetTagSrational(tinydngwriter::TIFFTAG_COLOR_MATRIX2, color_matrix2, 9);
	dng_image.SetTagSrational(tinydngwriter::TIFFTAG_CAMERA_CALIBRATION2, camera_calibration2, 9);
	//double forward_matrix[9] = { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
	//dng_image.SetTagSrational(tinydngwriter::TIFFTAG_FORWARD_MATRIX1, forward_matrix, 9);

	glm::vec3 gain(1.0);
	double analog_balance[3] = { gain.x,  gain.y,  gain.z};
	//double as_shot_neutral[3] = {0.9568, 1.0000, 0.9214}; //D55 in CIE XYZ
	double as_shot_neutral[3] = {0.9505, 1.0000, 1.0890}; //D65 in CIE XYZ
	double baseline_exposure = 0.5f;

	dng_image.SetTagRational(tinydngwriter::TIFFTAG_ANALOG_BALANCE, analog_balance, 3);
	dng_image.SetTagRational(tinydngwriter::TIFFTAG_AS_SHOT_NEUTRAL, as_shot_neutral, 3);
	dng_image.SetTagSrational(tinydngwriter::TIFFTAG_BASELINE_EXPOSURE, &baseline_exposure, 1);

	std::vector<uint16_t> buf;
	buf.resize(res.x * res.y * 3);
	for (size_t i = 0; i < res.x * res.y; ++i)
	{
		glm::vec3 out = sensor_response_buffer[i] * exp * powf(2.0f, -1.0f) * powf(2.0f, -baseline_exposure);
		//glm::vec3 out = glm::vec3(0.9505, 1.0000, 1.0890) * 0.18f * powf(2.0f, -1.0f) * powf(2.0f, -baseline_exposure[0]);

		out = clamp(out, 0.0f, 1.0f);
		buf[3 * i + 0] = (uint16_t)(out.r * 0xffff + 0.5f);
		buf[3 * i + 1] = (uint16_t)(out.g * 0xffff + 0.5f);
		buf[3 * i + 2] = (uint16_t)(out.b * 0xffff + 0.5f);
	}
	dng_image.SetImageData(reinterpret_cast<uint8_t*>(buf.data()), buf.size() * sizeof(uint16_t));

	tinydngwriter::DNGWriter dng_writer(big_endian);
	bool ret = dng_writer.AddImage(&dng_image);

	std::string err;
	ret = dng_writer.WriteToFile(file_name.c_str(), &err);
}