#include "camera.hpp"

Camera::Camera(glm::uvec2 sensor_res, glm::vec2 sensor_size, float focal_length, float aperture_stops, float squeze) :
	sensor_res(sensor_res), sensor_size(sensor_size), _focal_length(focal_length), _aperture_stops(aperture_stops), iso(100.0f), _squeeze(squeze)
{
	sensor_response_buffer.resize(sensor_res.x * sensor_res.y);
	albedo_buffer.resize(sensor_res.x * sensor_res.y);

	set_aperature(aperture_stops);
	set_focal_length(focal_length);
	look_at({ 0.0, 0.0, 0.0 }, { 0.0, 0.0, -1.0 }, { 0.0, 1.0, 0.0 });

	_device = oidnNewDevice(OIDN_DEVICE_TYPE_DEFAULT);
	oidnCommitDevice(_device);
	_filter = oidnNewFilter(_device, "RT");
	_albedo_filter = oidnNewFilter(_device, "RT");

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
	_effective_aperture_size = glm::vec2(1.0f / (_squeeze * _squeeze), 1.0f) * _focal_length / _aperture_stops / 2.0f * 0.001f;
	_focal_plane_size.y = (sensor_size.y / 2.0f) / _focal_length;
	_focal_plane_size.x = _focal_plane_size.y * float(sensor_size.x) / float(sensor_size.y) * _squeeze;
}

void Camera::set_aperature(float aperture_stops)
{
	_aperture_stops = aperture_stops;
	_effective_aperture_size = glm::vec2(1.0f /*/ (_squeeze * _squeeze)*/, 1.0f) * _focal_length / _aperture_stops / 2.0f * 0.001f;
}


Ray Camera::generate_ray(const glm::uvec2& pixel_pos, RandomNumberGenerator& rng, bool sample_pixel, bool sample_aperature)
{

	glm::vec2 uv = (glm::vec2(pixel_pos) + (sample_pixel ? rng.randv2() : glm::vec2(0.5f))) / glm::vec2(sensor_res) * glm::vec2(2.0f) - glm::vec2(1.0f);
	uv *= glm::vec2(1.0f, -1.0f) * _focal_plane_size;

	glm::vec2 appurature_sample = (sample_aperature ? rng.sample_circle() * _effective_aperture_size : glm::vec2(0.0f));
	glm::vec3 appurature_offset = _x * appurature_sample.x + _y * appurature_sample.y;

	Ray ray;
	ray.o = _position + appurature_offset;
	ray.t_min = 1.0f / 1024.0f;
	ray.d = /*glm::normalize*/((_x * uv.x + _y * uv.y - _z) - appurature_offset * _inv_focal_depth);
	ray.t_max = 1024.0f * 1024.0f;

	return ray;
}

static void sample_pdf(const std::vector<float>& cdf, const std::vector<float>& pdf, RandomNumberGenerator& rng, uint& sample_index, float& sample_pdf)
{
	sample_index = 0;
	uint end = cdf.size();

	float rand = rng.randf();
	while((sample_index + 1) != end)
	{
		uint middle = (sample_index + end) / 2;
		if(rand >= cdf[middle]) sample_index = middle;
		else                    end = middle;
	}

	sample_pdf = pdf[sample_index];
}

uint Camera::generate_lambda(const glm::uvec2& pixel_pos, RandomNumberGenerator& rng, float& pdf)
{
	uint lambda;
	sample_pdf(_lambda_cdf, _lambda_pdf, rng, lambda, pdf);
	lambda += 390;
	return lambda;
}

void Camera::denoise_sensor()
{
	oidnSetFilter1b(_albedo_filter, "hdr", false); // image is HDR
	oidnSetSharedFilterImage(_albedo_filter, "color", albedo_buffer.data(), OIDN_FORMAT_FLOAT3, sensor_res.x, sensor_res.y, 0, 0, 0);
	oidnSetSharedFilterImage(_albedo_filter, "output", albedo_buffer.data(), OIDN_FORMAT_FLOAT3, sensor_res.x, sensor_res.y, 0, 0, 0);
	oidnCommitFilter(_albedo_filter);
	oidnExecuteFilter(_albedo_filter);

	oidnSetFilter1b(_filter, "hdr", true); // image is HDR
	oidnSetFilter1b(_filter, "cleanAux", false);
	oidnSetSharedFilterImage(_filter, "color", sensor_response_buffer.data(), OIDN_FORMAT_FLOAT3, sensor_res.x, sensor_res.y, 0, 0, 0);
	oidnSetSharedFilterImage(_filter, "albedo", albedo_buffer.data(), OIDN_FORMAT_FLOAT3, sensor_res.x, sensor_res.y, 0, 0, 0); // optional
	//oidnSetSharedFilterImage(_filter, "normal", normals, OIDN_FORMAT_FLOAT3, sensor_res.x, sensor_res.y, 0, 0, 0); // optional
	oidnSetSharedFilterImage(_filter, "output", sensor_response_buffer.data(), OIDN_FORMAT_FLOAT3, sensor_res.x, sensor_res.y, 0, 0, 0);
	oidnCommitFilter(_filter);
	oidnExecuteFilter(_filter);
}

glm::vec3 Camera::linear_sensor_response(float randiance, uint lambda)
{
	return randiance * cie_xyz_bar[lambda];
}

glm::vec3 Camera::tonemap_sensor_response(const glm::vec3& sensor_response)
{
	//tonemap
	glm::vec3 out = xyz_to_lrgb(sensor_response) * iso * 0.01f * 0.5f;
	out = glm::max(glm::vec3(0.0f), out - glm::vec3(0.004f));
	out = (out * (6.2f * out + 0.5f)) / (out * (6.2f * out + 1.7f) + 0.06f);
	out = clamp(out, 0.0f, 1.0f);
	return out;
}

void Camera::copy_pixel(uint index, uint8_t* target)
{
	glm::vec3 out = tonemap_sensor_response(sensor_response_buffer[index]);
	target[0] = (uint8_t)(out[0] * 255.0f + 0.5f);
	target[1] = (uint8_t)(out[1] * 255.0f + 0.5f);
	target[2] = (uint8_t)(out[2] * 255.0f + 0.5f);
	target[3] = (uint8_t)(1.0f * 255.0f + 0.5f);
}

void Camera::copy_pixel(uint x, uint y, uint8_t* target)
{
	uint index = (y * sensor_res.x + x);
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
	dng_image.SetImageWidth(sensor_res.x);
	dng_image.SetImageLength(sensor_res.y);
	dng_image.SetRowsPerStrip(sensor_res.y);

	// SetSamplesPerPixel must be called before SetBitsPerSample()
	dng_image.SetSamplesPerPixel(3);
	uint16_t bps[3] = { 16, 16, 16 };
	dng_image.SetBitsPerSample(3, bps);

	dng_image.SetPlanarConfig(tinydngwriter::PLANARCONFIG_CONTIG);
	dng_image.SetCompression(tinydngwriter::COMPRESSION_NONE);
	dng_image.SetPhotometric(tinydngwriter::PHOTOMETRIC_LINEARRAW);

	dng_image.SetOrientation(1);
	dng_image.SetXResolution(1.0);
	dng_image.SetYResolution(1.0/_squeeze);
	dng_image.SetResolutionUnit(tinydngwriter::RESUNIT_NONE);

	//camera calibration matrices
	uint16_t d65_exif = 21; uint16_t unknown = 0;
	dng_image.SetTagShort(tinydngwriter::TIFFTAG_CALIBRATION_ILLUMINANT1, &d65_exif, 1);

	//CM: ColorMatrix1 (SRATIONAL 3x3)
	double color_matrix1[9] = { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
	dng_image.SetTagSrational(tinydngwriter::TIFFTAG_COLOR_MATRIX1, color_matrix1, 9);

	//CC: CameraCalibration1 (SRATIONAL 3x3)
	double camera_calibration1[9] = { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
	dng_image.SetTagSrational(tinydngwriter::TIFFTAG_CAMERA_CALIBRATION1, camera_calibration1, 9);
	
	//AB: AnalogBalance (RATIONAL 3)
	glm::vec3 gain(1.0);
	double analog_balance[3] = { gain.x,  gain.y,  gain.z};
	dng_image.SetTagRational(tinydngwriter::TIFFTAG_ANALOG_BALANCE, analog_balance, 3);

	//AS: Shot NEUTRAL(RATIONAL 3)
	double as_shot_neutral[3] = {0.9568, 1.0000, 0.9214}; //D55 in CIE XYZ
	dng_image.SetTagRational(tinydngwriter::TIFFTAG_AS_SHOT_NEUTRAL, as_shot_neutral, 3);

	//linerzation table
	//uint16_t linerzation_table[256]; //D55 in CIE XYZ
	//for(uint i = 0; i < 256; ++i)
	//	linerzation_table[i] = (uint16_t)(0xffff * powf(i / 255.0f, 2.2) + 0.5);
	//dng_image.SetTagShort(tinydngwriter::TIFFTAG_LINEARIZATION_TABLE, linerzation_table, 256);

	//FM: ForwardMatrix (SRATIONAL 3x3)
	//double forward_matrix[9] = { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
	//dng_image.SetTagSrational(tinydngwriter::TIFFTAG_FORWARD_MATRIX1, forward_matrix, 9);

	std::vector<uint16_t> buf;
	buf.resize(sensor_res.x * sensor_res.y * 3);
	for (size_t i = 0; i < sensor_res.x * sensor_res.y; ++i)
	{
		glm::vec3 out = sensor_response_buffer[i] * iso * 0.01f * 0.5f;
		//glm::vec3 out = glm::vec3(0.9568, 1.0000, 0.9214) / 0.9594f * glm::vec3(0.18f) * 0.5f;
		//out = pow(out, glm::vec3(1.0 / 2.2));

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