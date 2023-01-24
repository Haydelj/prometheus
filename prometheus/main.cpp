#include "stdafx.hpp"

#include "path-tracer.hpp"

uint final_samples_per_pixel = 64;
uint preview_samples_per_pixel = 1;
uint max_path_depth = 16;

const uint aspect_width = 3;
const uint aspect_height = 2;
const float sensor_size = 24.0f;

const uint final_size = 24 * 1024 * 1024;
const uint final_width  = static_cast<uint>(sqrt(final_size * aspect_width / aspect_height) / 16 + 0.5f) * 16;
const uint final_height = static_cast<uint>((final_width * aspect_height / aspect_width) / 16 + 0.5f) * 16;

const uint preview_size = 1 * 1024 * 1024;
const uint preview_width  = static_cast<uint>(sqrt(preview_size * aspect_width / aspect_height) / 16 + 0.5f) * 16;
const uint preview_height = static_cast<uint>((preview_width * aspect_height / aspect_width) / 16 + 0.5f) * 16;

const float squeeze = 1.0f;

Scene scene("./res/", "s-91x-pegasus.obj", "./res/textures/", "spruit_sunrise_4k.hdr");
//Scene scene("./res/", "sponza.obj", "./res/textures/", "kloofendal_38d_partly_cloudy_puresky_4k.hdr");
Camera camera({preview_width, preview_height}, {aspect_width <= aspect_height ? sensor_size :  sensor_size * aspect_width / aspect_height,  aspect_height <= aspect_width ? sensor_size : sensor_size * aspect_height / aspect_width }, 50.0f, 1.4f, squeeze);
PathTracer path_tracer(&scene, &camera);

float camera_rotation = PI_F;
float camera_inclination = 0.0f;
float camera_focal_distance = 5.0f;

float camera_rotation_delta = 0.0f;
float camera_inclination_delta= 0.0f;

float camera_focal_length = 40.0f;
float camera_iso = 100.0f;
int camera_aperature_index = 2;
glm::vec3 camera_position(0.0f, 0.0f, -5.0f);
glm::vec3 up(0.0f, 1.0f, 0.0f);

bool focus = false;
glm::vec2 prev_mouse_pos = glm::vec2(preview_width / 2, preview_height / 2);
glm::vec2 curr_mouse_pos = glm::vec2(preview_width / 2, preview_height / 2);
bool key_states[256];

bool full_res{false};

uint photo_count = 0;
uint render_state = 0;

uint8_t frame_buffer[2 * final_size * 4];

std::chrono::steady_clock::time_point frame_start;
std::chrono::steady_clock::time_point last_mip_update;
float time_estimate;

std::vector<PathTracer::Tile> updated_tiles;
uint tiles_rendered = 0;

using namespace std::chrono_literals;

GLint gl_shader_program;
GLuint gl_render_texture_id;

std::thread* render_thread;

static void run_copy_shader()
{
	glUseProgram(gl_shader_program);
	glActiveTexture(GL_TEXTURE0);
	glBindTexture(GL_TEXTURE_2D, gl_render_texture_id);

	glBegin(GL_TRIANGLES);
	glVertex3f(-1.0f, -1.0f, 0.0f);
	glVertex3f(3.0f, -1.0f, 0.0f);
	glVertex3f(-1.0f, 3.0f, 0.0f);
	glEnd();

	glutSwapBuffers();
}

static void display_camera_sensor_data(bool gen_mip = true)
{
	camera.copy_frame_buffer(frame_buffer);
	glBindTexture(GL_TEXTURE_2D, gl_render_texture_id);
	glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, camera.sensor_res.x, camera.sensor_res.y, 0, GL_RGBA, GL_UNSIGNED_BYTE, frame_buffer);
	if(gen_mip) glGenerateMipmap(GL_TEXTURE_2D);
	glBindTexture(GL_TEXTURE_2D, 0);
	run_copy_shader();
}

static void change_res(glm::uvec2 res)
{
	camera.set_sensor_res({ res.x, res.y });
	path_tracer.generate_tiles();
	path_tracer.render(); //block

	display_camera_sensor_data(true);
}

void key_down(unsigned char key, int x, int y)
{
	path_tracer.frames_accumulated = 0;
	if (key == 27)
	{
		if (render_state == 0)
		{
			if (glutGetWindow()) glutDestroyWindow(glutGetWindow());
		}
		else
		{
			path_tracer.ray_cast = true;
			path_tracer.set_max_bounces(4);
			path_tracer.set_samples_per_pixel(1);

			change_res({ preview_width, preview_height });
			render_state = 0;
		}
	}
	if(key == 13)
	{
		//focus = false;
		//glutSetCursor(GLUT_CURSOR_INHERIT);
		if(render_state == 0) render_state = 1;
		if(render_state == 4) render_state = 5;
		if(render_state == 6) render_state = 7;
	}
	if(key == 'p')
	{
		path_tracer.ray_cast = !path_tracer.ray_cast;
	}
	if(key == 'f')
	{
		full_res = !full_res;
	}
	if(key == 'n')
	{
		path_tracer.use_nee = !path_tracer.use_nee;
	}
	key_states[key] = true;
}

void key_up(unsigned char key, int x, int y)
{
	key_states[key] = false;
}

void mouse_input(int button, int state, int x, int y)
{
	if(button == GLUT_LEFT_BUTTON && state == 0)
	{
		path_tracer.frames_accumulated = 0;
		if(glutGetModifiers() & GLUT_ACTIVE_SHIFT)
		{
			focus = !focus;
			if(focus)
			{
				glutWarpPointer(preview_width / 2, preview_height / 2);
				glutSetCursor(GLUT_CURSOR_NONE);
			}
			else
			{
				glutSetCursor(GLUT_CURSOR_INHERIT);
			}
		}
		else
		{
			RandomNumberGenerator rng;
			Ray ray;
			if(focus) ray = camera.generate_ray({preview_width / 2, preview_height / 2}, rng, false, false);
			else      ray = camera.generate_ray({x / squeeze, y}, rng, false, false);
			Hit hit; hit.t = ray.t_max;
			__intersect(ray, scene.packed_nodes, scene.mesh, hit);
			camera_focal_distance = hit.t;
		}
	}
}

void cursor_movment(int x, int y)
{
	if(focus)
	{
		path_tracer.frames_accumulated = 0;
		glutWarpPointer(preview_width / 2, preview_height / 2);
	}
}

void cursor_movment_passive(int x, int y)
{
	if(focus)
	{
		path_tracer.frames_accumulated = 0;
		glm::vec2 curr_mouse_pos = glm::vec2(x, y);
		camera_rotation_delta = (curr_mouse_pos.x - prev_mouse_pos.x) / 32.0f / camera_focal_length;
		camera_inclination_delta = (curr_mouse_pos.y - prev_mouse_pos.y) / 32.0f / camera_focal_length;
	}
}

void mouse_wheel(int button, int dir, int x, int y)
{
	path_tracer.frames_accumulated = 0;
	if(key_states['z'])
	{
		if(camera_focal_length < 50.0f) camera_focal_length += dir;
		else                            camera_focal_length += dir * 2;
	}
	else if(key_states['x'])
	{
		camera_aperature_index += dir;
	}
	else if(key_states['e'])
	{
		camera_iso += camera_iso * dir * 0.1f;
	}
	else if (key_states['q'])
	{
		if (dir > 0)                          final_samples_per_pixel *= 2;
		else if (final_samples_per_pixel > 1) final_samples_per_pixel /= 2;

		preview_samples_per_pixel = std::max(1u, final_samples_per_pixel / 64u);
	}
	else camera_focal_distance += dir * camera_focal_distance / camera_focal_length * 2.0f;

	camera_focal_length = std::max(9.0f, camera_focal_length);
	camera_aperature_index = glm::clamp(camera_aperature_index, -1, 10);
}

void update()
{
	glutPostRedisplay();
}

inline float evaluate_henyey_greenstein_phase(float g, float cos_theta)
{
	float g2 = g * g;
	float d = 1.0f + g2 - 2.0f * g * cos_theta;
	d = fast_sqrtf(std::abs(d * d * d));
	return 0.25f / PI_F * (1.0f - g2) / d;
}

void draw()
{
	if(render_state == 0)
	{		//update camera
		glm::vec3 camera_direction = glm::normalize(glm::vec3(sin(camera_rotation) * cos(camera_inclination), -sin(camera_inclination), -cos(camera_rotation) * cos(camera_inclination)));
		glm::vec3 tangent = glm::normalize(glm::cross(camera_direction, up));

		if(focus)
		{
			glutWarpPointer(preview_width / 2, preview_height / 2);

			auto time = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::high_resolution_clock::now() - frame_start);
			float seconds = static_cast<float>(time.count()) / 1000.0f;

			camera_rotation += camera_rotation_delta * 30.0f * seconds;
			camera_inclination += camera_inclination_delta * 30.0f * seconds;
			camera_inclination = glm::clamp(camera_inclination, PI_F * -0.49f, PI_F * 0.49f);

			glm::vec3 camera_movment(0.0f);
			if(key_states['w']) camera_movment += camera_direction;
			if(key_states['s']) camera_movment -= camera_direction;
			if(key_states['d']) camera_movment += tangent;
			if(key_states['a']) camera_movment -= tangent;
			if(key_states[' ']) camera_movment += up;
			if(key_states['c']) camera_movment -= up;
			if(glm::length(camera_movment) > 0.01f) camera_movment = glm::normalize(camera_movment);
			camera_position += camera_movment * 2.0f * seconds;
		}

		camera_direction = glm::normalize(glm::vec3(sin(camera_rotation) * cos(camera_inclination), -sin(camera_inclination), -cos(camera_rotation) * cos(camera_inclination)));
		camera.look_at(camera_position, camera_position + camera_direction * camera_focal_distance, up);
		camera.set_aperature(powf(2.0f, camera_aperature_index * 0.5f));
		camera.set_focal_length(camera_focal_length);
		camera.set_iso(camera_iso);

		//render
		frame_start = std::chrono::high_resolution_clock::now();
		path_tracer.render(); //block
		path_tracer.frames_accumulated++;

		auto time = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::high_resolution_clock::now() - frame_start);
		float seconds = static_cast<float>(time.count()) / 1000.0f;
		uint64_t rays = path_tracer.ray_count;
		float rays_per_second = static_cast<float>(rays) / seconds;
		
		char buffer[2048];
		sprintf_s(buffer,"%0.0fmm | f%0.2f | %dspp | %0.1fMp | %0.2ffps", camera_focal_length, powf(2.0f, camera_aperature_index * 0.5f), final_samples_per_pixel, static_cast<float>(full_res ? final_size : preview_size) / 1024 / 1024,  1.0f / seconds/*, rays_per_second / 1'000'000.0f*/);
		glutSetWindowTitle(buffer);
		printf("\r%s", buffer);

		display_camera_sensor_data(false);
	}
	else if(render_state == 1)
	{
		path_tracer.frames_accumulated = 0;
		glutSetWindowTitle("Rendering Preview");
		printf("\n");
		//printf("\r                                                                                                               \r");
		
		frame_start = std::chrono::high_resolution_clock::now();

		path_tracer.ray_cast = false;
		path_tracer.set_max_bounces(max_path_depth);
		path_tracer.set_samples_per_pixel(preview_samples_per_pixel);
		if(full_res) change_res({final_width, final_height});
		else         change_res({preview_width, preview_height});

		auto time = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::high_resolution_clock::now() - frame_start);
		float seconds = static_cast<float>(time.count()) / 1000.0f;
		uint64_t rays = path_tracer.ray_count;
		float rays_per_second = static_cast<float>(rays) / seconds;
		time_estimate = seconds * final_samples_per_pixel / preview_samples_per_pixel;
		printf("MR/s: %.2f | Time Est: %.2fs\n", rays_per_second / 1'000'000.0f, time_estimate);

		render_state = 2;
	}
	else if (render_state == 2)
	{
		glutSetWindowTitle("Denoising Preview");
		camera.denoise();
		display_camera_sensor_data();

		tiles_rendered = 0;
		for (uint i = 0; i < path_tracer.tile_update_mask.size(); ++i)
			path_tracer.tile_update_mask[i] = false;

		path_tracer.set_samples_per_pixel(final_samples_per_pixel);
		frame_start = std::chrono::high_resolution_clock::now();

		path_tracer.done = false;
		render_thread = new std::thread(&PathTracer::render, &path_tracer);

		render_state = 3;
	}
	else if (render_state == 3)
	{
		std::this_thread::sleep_for(32ms);

		if(path_tracer.done)
		{
			render_thread->join();
			delete render_thread;

			auto time = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::high_resolution_clock::now() - frame_start);
			float seconds = static_cast<float>(time.count()) / 1000.0f;
			uint64_t rays = path_tracer.ray_count;
			float rays_per_second = static_cast<float>(rays) / seconds;
			printf("MR/s: %.2f | Time: %.2fs\n", rays_per_second / 1'000'000.0f, seconds);

			render_state = 4;
		}

		for (uint i = 0; i < path_tracer.tile_update_mask.size(); ++i)
			if (path_tracer.tile_update_mask[i])
			{
				updated_tiles.push_back(path_tracer.tiles[i]);
				path_tracer.tile_update_mask[i] = false;
			}

		uint8_t tile[TILE_SIZE * TILE_SIZE * 4];
		for (uint t = 0; t < updated_tiles.size(); ++t)
		{
			for (uint j = 0; j < TILE_SIZE; ++j)
				for (uint i = 0; i < TILE_SIZE; ++i)
				{
					uint x = updated_tiles[t].x + i;
					uint y = updated_tiles[t].y + j;
					camera.copy_pixel(x, y, &tile[(j * TILE_SIZE + i) * 4]);
				}

			glBindTexture(GL_TEXTURE_2D, gl_render_texture_id);
			glTexSubImage2D(GL_TEXTURE_2D, 0, updated_tiles[t].x, updated_tiles[t].y, TILE_SIZE, TILE_SIZE, GL_RGBA, GL_UNSIGNED_BYTE, tile);
			glBindTexture(GL_TEXTURE_2D, 0);
		}

		glBindTexture(GL_TEXTURE_2D, gl_render_texture_id);
		glGenerateMipmap(GL_TEXTURE_2D);
		glBindTexture(GL_TEXTURE_2D, 0);

		tiles_rendered += updated_tiles.size();
		updated_tiles.clear();


		//auto time = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::high_resolution_clock::now() - frame_start);
		//float seconds = static_cast<float>(time.count()) / 1000.0f;
		//float progress_f = std::min(seconds / time_estimate * 100.0f, 100.0f);
		float progress_f = static_cast<float>(tiles_rendered) / path_tracer.tiles.size() * 100.0f;
		uint progress_i = static_cast<uint>(progress_f + 0.5f) / 5;

		char buffer[2048];
		uint buffer_end = sprintf_s(buffer, "Progress: %0.2f%% [", progress_f);
		for (uint i = 0; i < 20; ++i)
			if (i < progress_i) buffer[buffer_end + i] = '=';
			else 	            buffer[buffer_end + i] = ' ';
		buffer_end += 20;
		buffer[buffer_end++] = ']';
		buffer[buffer_end++] = '\0';

		glutSetWindowTitle(buffer);

		run_copy_shader();
	}
	else if(render_state == 4)
	{
		camera.set_iso(camera_iso);
		display_camera_sensor_data();
	}
	else if(render_state == 5)
	{
		glutSetWindowTitle("Denoising Image");
		camera.denoise();
		display_camera_sensor_data();
		glutSetWindowTitle("Finished!");

		render_state = 6;
	}
	else if (render_state == 6)
	{
		camera.set_iso(camera_iso);
		display_camera_sensor_data();
	}
	else if (render_state == 7)
	{
		glutSetWindowTitle("Saving Image");
		//save to file
		std::string file_name = "./output/prometheus_" + std::to_string(time(NULL)) + ".dng";
		printf("Saving: %s\r", file_name.c_str());
		camera.save_frame_buffer(file_name);
		printf("Saved: %s \n\n", file_name.c_str());

		path_tracer.ray_cast = true;
		path_tracer.set_max_bounces(4);
		path_tracer.set_samples_per_pixel(1);

		change_res({ preview_width, preview_height });
		render_state = 0;
	}
}

inline glm::vec3 sample_henyey_greenstein_phase(float g, RandomNumberGenerator& rng)
{
	float cos_theta;
	if(std::abs(g) < 1.0e-3f)
	{
		cos_theta = rng.randf() * 2.0f - 1.0f;
	}
	else
	{
		float g2 = g * g;
		float sqr_term = (1.0f - g2) / (1.0f - g + 2.0f * g * rng.randf());
		cos_theta = (1.0f + g2 - sqr_term * sqr_term) / (2.0f * g);
	}
	cos_theta = glm::clamp(cos_theta, -1.0f, 1.0f);

	float phi = rng.randf() * PI_F * 2.0f;
	float sin_theta = fast_sqrtf(1.0f - cos_theta * cos_theta);
	return glm::vec3(sin_theta * cosf(phi), sin_theta * sinf(phi), cos_theta);
}

void initalize_renderer()
{
	//opengl render texture
	glGenTextures(1, &gl_render_texture_id);
	glBindTexture(GL_TEXTURE_2D, gl_render_texture_id);
	glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, preview_width, preview_height, 0, GL_RGBA, GL_UNSIGNED_BYTE, frame_buffer);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);

	glGenerateMipmap(GL_TEXTURE_2D);
	glBindTexture(GL_TEXTURE_2D, 0);

	//opengl copy shader
	const char* vshader = "#version 330\nlayout(location = 0) in vec3 i_position; out vec2 _texture_coord; void main(){_texture_coord = i_position.xy * 0.5 + 0.5; gl_Position = vec4(i_position.xy, 0.0, 1.0);}";
	uint vertex_shader = glCreateShader(GL_VERTEX_SHADER);
	glShaderSource(vertex_shader, 1, &vshader, NULL);
	glCompileShader(vertex_shader);

	const char* fshader = "#version 330\nin vec2 _texture_coord; out vec4 o_frag_color; uniform sampler2D u_texture; void main(){vec3 color = texture(u_texture, _texture_coord * vec2(1.0, -1.0)).rgb; o_frag_color = vec4(color, 1.0f);}";
	uint fragment_shader = glCreateShader(GL_FRAGMENT_SHADER);
	glShaderSource(fragment_shader, 1, &fshader, NULL);
	glCompileShader(fragment_shader);

	glDeleteProgram(gl_shader_program);
	gl_shader_program = glCreateProgram();
	glAttachShader(gl_shader_program, vertex_shader);
	glAttachShader(gl_shader_program, fragment_shader);
	glLinkProgram(gl_shader_program);

	glUniform1i(glGetUniformLocation(gl_shader_program, "u_texture"), 0);

	path_tracer.ray_cast = true;
	path_tracer.set_max_bounces(4);
	path_tracer.set_samples_per_pixel(1);

	printf("\n");
}

void uninitalize_renderer()
{
	glDeleteTextures(1, &gl_render_texture_id);
	glDeleteShader(gl_shader_program);
}

int main(int argc, char* argv[])
{
	uint morton = mortonize({1023, 1023});
	printf("%d\n", morton);

	_CrtSetDbgFlag(~0);
	{
		glutInit(&argc, argv);
		glutSetOption(GLUT_ACTION_ON_WINDOW_CLOSE, GLUT_ACTION_GLUTMAINLOOP_RETURNS);
		glutInitDisplayMode(GLUT_RGBA | GLUT_DOUBLE);
		glutInitWindowSize(preview_width * squeeze, preview_height);
		glutCreateWindow("Prometheus");

		glViewport(0, 0, preview_width, preview_height);

		if(GLenum res = glewInit() != GLEW_OK)
		{
			fprintf(stderr, "Error: '%s'\n", glewGetErrorString(res));
			return 1;
		}

		//printf("const float cie_xyz_bar[391] = {");
		//for (uint i = 0; i < 391; ++i)
		//{
		//	uint lambda = 390 + 391;
		//	printf("{%.6ef, %.6ef, %.6ef}, ", cie_xyz_bar[lambda].r, cie_xyz_bar[lambda].g, cie_xyz_bar[lambda].b);
		//}
		//printf("};\n");

		glutKeyboardFunc(key_down);
		glutKeyboardUpFunc(key_up);
		glutMouseFunc(mouse_input);
		glutMouseWheelFunc(mouse_wheel);
		glutMotionFunc(cursor_movment);
		glutPassiveMotionFunc(cursor_movment_passive);
		glutIdleFunc(update);
		glutDisplayFunc(draw);

		glm::vec3 camera_direction = glm::normalize(glm::vec3(sin(camera_rotation) * cos(camera_inclination), -sin(camera_inclination), -cos(camera_rotation) * cos(camera_inclination)));
		glm::vec3 tangent = glm::normalize(glm::cross(camera_direction, up));

		if(focus)
		{
			glm::vec3 camera_movment(0.0f);
			if(key_states['w']) camera_movment += camera_direction;
			if(key_states['s']) camera_movment -= camera_direction;
			if(key_states['d']) camera_movment += tangent;
			if(key_states['a']) camera_movment -= tangent;
			if(key_states[' ']) camera_movment += up;
			if(key_states['c']) camera_movment -= up;
			if(glm::length(camera_movment) > 0.01f) camera_movment = glm::normalize(camera_movment);
			camera_position += camera_movment * 10.0f / 144.0f;
		}

	#if 0
		camera.look_at(camera_position, camera_position + camera_direction * camera_focal_distance, up);
		camera.set_aperature(powf(2.0f, camera_aperature_index * 0.5f));
		camera.set_focal_length(camera_focal_length);
		camera.set_iso(camera_iso);

		path_tracer.ray_cast = false;
		path_tracer.set_max_bounces(16);
		path_tracer.set_samples_per_pixel(16);
		path_tracer.render();

		while(!path_tracer.done.load()) std::this_thread::yield(); //block

		return 0;
	#endif

		initalize_renderer();
		glutMainLoop();
		uninitalize_renderer();
	}
	assert(_CrtDumpMemoryLeaks() == 0);

	return 0;
}