#include "stdafx.hpp"

#include "path-tracer.hpp"

constexpr uint samples_per_pixel = 1024;
constexpr uint max_path_depth = 16;

constexpr uint final_size = 2048;
constexpr uint final_width = final_size * 3;
constexpr uint final_height = final_size * 2;

constexpr uint size = 512;
constexpr uint width = size * 3;
constexpr uint height = size * 2;

Scene scene("./res/", "cornell-scene.obj");
Camera camera({width, height}, {36.0f, 24.0f}, 50.0f, 1.4f);
PathTracer path_tracer(&scene, &camera);

float camera_rotation = 0.0f;
float camera_inclination = 0.0f;
float camera_focal_distance = 5.0f;

float camera_rotation_delta = 0.0f;
float camera_inclination_delta= 0.0f;

float camera_focal_length = 50.0f;
float camera_iso = 100.0f;
int camera_aperature_index = 1;
glm::vec3 camera_position(0.0f, 0.0f, 5.0f);
glm::vec3 up(0.0f, 1.0f, 0.0f);

bool focus = false;
glm::vec2 prev_mouse_pos = glm::vec2(width / 2, height / 2);
glm::vec2 curr_mouse_pos = glm::vec2(width / 2, height / 2);
bool key_states[256];

uint photo_count = 0;
uint render_state = 0;

uint8_t frame_buffer[std::max(width * height, final_width * final_height) * 4];

std::chrono::steady_clock::time_point frame_start;

std::vector<PathTracer::Tile> updated_tiles;

using namespace std::chrono_literals;

void key_down(unsigned char key, int x, int y)
{
	if(key == 27) if(glutGetWindow()) glutDestroyWindow(glutGetWindow());
	if(key == 13)
	{
		//focus = false;
		//glutSetCursor(GLUT_CURSOR_INHERIT);
		if(render_state == 0) render_state = 1;
		if(render_state == 3) render_state = 4;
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
		if(glutGetModifiers() & GLUT_ACTIVE_SHIFT)
		{
			focus = !focus;
			if(focus)
			{
				glutWarpPointer(width / 2, height / 2);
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
			if(focus) ray = camera.generate_ray({width / 2, height / 2}, rng, false, false);
			else      ray = camera.generate_ray({x, y}, rng, false, false);
			Hit hit; hit.t = ray.t_max;
			intersect(ray, path_tracer.packed_nodes, scene.mesh, hit);
			camera_focal_distance = hit.t;
		}
	}
}

void cursor_movment(int x, int y)
{
	if(focus)
	{
		glutWarpPointer(width / 2, height / 2);
	}
}

void cursor_movment_passive(int x, int y)
{
	if(focus)
	{
		glm::vec2 curr_mouse_pos = glm::vec2(x, y);
		camera_rotation_delta = (curr_mouse_pos.x - prev_mouse_pos.x) / 32.0f / camera_focal_length;
		camera_inclination_delta = (curr_mouse_pos.y - prev_mouse_pos.y) / 32.0f / camera_focal_length;
	}
}

void mouse_wheel(int button, int dir, int x, int y)
{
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
	else camera_focal_distance += dir * camera_focal_distance / camera_focal_length * 2.0f;

	camera_focal_length = std::max(9.0f, camera_focal_length);
	camera_aperature_index = glm::clamp(camera_aperature_index, -1, 10);
}

void update()
{
	glutPostRedisplay();
}

GLint gl_shader_program;
GLuint gl_render_texture_id;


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

static void change_res(glm::uvec2 res)
{
	camera.set_sensor_res({res.x, res.y});
	path_tracer.generate_tiles();
	path_tracer.render();

	while(!path_tracer.done) std::this_thread::yield(); //block

	camera.copy_frame_buffer(frame_buffer);
	glBindTexture(GL_TEXTURE_2D, gl_render_texture_id);
	glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, res.x, res.y, 0, GL_RGBA, GL_UNSIGNED_BYTE, frame_buffer);
	glBindTexture(GL_TEXTURE_2D, 0);
	run_copy_shader();
}

void draw()
{
	if(render_state == 0)
	{		//update camera
		glm::vec3 camera_direction = glm::normalize(glm::vec3(sin(camera_rotation) * cos(camera_inclination), -sin(camera_inclination), -cos(camera_rotation) * cos(camera_inclination)));
		glm::vec3 tangent = glm::normalize(glm::cross(camera_direction, up));

		if(focus)
		{
			glutWarpPointer(width / 2, height / 2);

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
			camera_position += camera_movment * 1.0f * seconds;
		}

		camera_direction = glm::normalize(glm::vec3(sin(camera_rotation) * cos(camera_inclination), -sin(camera_inclination), -cos(camera_rotation) * cos(camera_inclination)));
		camera.look_at(camera_position, camera_position + camera_direction * camera_focal_distance, up);
		camera.set_aperature(powf(2.0f, camera_aperature_index * 0.5f));
		camera.set_focal_length(camera_focal_length);
		camera.set_iso(camera_iso);

		//render
		frame_start = std::chrono::high_resolution_clock::now();
		path_tracer.render();
		while(!path_tracer.done) _mm_pause(); //block

		auto time = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::high_resolution_clock::now() - frame_start);
		float seconds = static_cast<float>(time.count()) / 1000.0f;
		uint64_t rays = path_tracer.get_stats().ray_count;
		float rays_per_second = static_cast<float>(rays) / seconds;
		printf("\rFL: %0.2f | AP: %0.2f | FPS: %0.2f | Mpixels/s: %.2f", camera_focal_length, powf(2.0f, camera_aperature_index * 0.5f), 1.0f / seconds, rays_per_second / 1'000'000.0f);

		camera.copy_frame_buffer(frame_buffer);
		glBindTexture(GL_TEXTURE_2D, gl_render_texture_id);
		glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, frame_buffer);
		glBindTexture(GL_TEXTURE_2D, 0);
		run_copy_shader();
	}
	else if(render_state == 1)
	{
		printf("\r                                                                                                               \r");
		change_res({final_width, final_height});
		
		path_tracer.ray_cast = false;
		path_tracer.set_max_bounces(max_path_depth);
		path_tracer.set_samples_per_pixel(samples_per_pixel);

		frame_start = std::chrono::high_resolution_clock::now();
		path_tracer.render();
		render_state = 2;
	}
	else if (render_state == 2)
	{
		std::this_thread::sleep_for(16ms);
		if(path_tracer.done)
		{
			auto time = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::high_resolution_clock::now() - frame_start);
			float seconds = static_cast<float>(time.count()) / 1000.0f;
			uint64_t rays = path_tracer.get_stats().ray_count;
			float rays_per_second = static_cast<float>(rays) / seconds;
			printf("Mrays/s: %.2f | time: %.2fs\n", rays_per_second / 1'000'000.0f, seconds);

			render_state = 3;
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

		updated_tiles.clear();

		run_copy_shader();
	}
	else if(render_state == 3)
	{
		camera.set_iso(camera_iso);	
		camera.copy_frame_buffer(frame_buffer);
		glBindTexture(GL_TEXTURE_2D, gl_render_texture_id);
		glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, final_width, final_height, GL_RGBA, GL_UNSIGNED_BYTE, frame_buffer);
		glBindTexture(GL_TEXTURE_2D, 0);
		run_copy_shader();
	}
	else if(render_state == 4)
	{
		//save to file
		camera.denoise();
		printf("capture%d complete!\n", photo_count++);
		camera.save_frame_buffer("test.dng");

		path_tracer.ray_cast = true;
		path_tracer.set_max_bounces(1);
		path_tracer.set_samples_per_pixel(1);

		change_res({width, height});

		render_state = 0;
	}
}

void initalize_renderer()
{
	//opengl render texture
	glGenTextures(1, &gl_render_texture_id);
	glBindTexture(GL_TEXTURE_2D, gl_render_texture_id);
	glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, frame_buffer);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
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
	path_tracer.set_max_bounces(2);
	path_tracer.set_samples_per_pixel(1);
}

void uninitalize_renderer()
{
	glDeleteTextures(1, &gl_render_texture_id);
	glDeleteShader(gl_shader_program);
}

int main(int argc, char* argv[])
{
	SetThreadPriority(::GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);

	_CrtSetDbgFlag(~0);
	{
		glutInit(&argc, argv);
		glutSetOption(GLUT_ACTION_ON_WINDOW_CLOSE, GLUT_ACTION_GLUTMAINLOOP_RETURNS);
		glutInitDisplayMode(GLUT_RGBA | GLUT_DOUBLE);
		glutInitWindowSize(width, height);
		glutCreateWindow("Prometheus");

		glViewport(0, 0, width, height);

		if(GLenum res = glewInit() != GLEW_OK)
		{
			fprintf(stderr, "Error: '%s'\n", glewGetErrorString(res));
			return 1;
		}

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