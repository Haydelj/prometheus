#include "stdafx.hpp"

#include "path-tracer.hpp"

uint samples = 16;
uint max_bounces = 16;

const uint aspect_width = 3;
const uint aspect_height = 2;
const float sensor_size = 24.0f;

const uint final_size = 24 * 1024 * 1024;
const uint final_width  = static_cast<uint>(sqrt(final_size * aspect_width / aspect_height) / 16 + 0.5f) * 16;
const uint final_height = static_cast<uint>((final_width * aspect_height / aspect_width) / 16 + 0.5f) * 16;

const uint interactive_size = final_size / 16;
const uint interactive_width  = static_cast<uint>(sqrt(interactive_size * aspect_width / aspect_height) / 16 + 0.5f) * 16;
const uint interactive_height = static_cast<uint>((interactive_width * aspect_height / aspect_width) / 16 + 0.5f) * 16;

//Scene scene("./res/", "porsche964.obj", "./res/textures/", "./res/textures/kloofendal_48d_partly_cloudy_puresky_4k.hdr");
//Scene scene("./res/", "v8.obj", "./res/textures/");
//Scene scene("./res/", "s-91x-pegasus.obj", "./res/textures/");
Scene scene("./res/", "spacesuite.obj", "./res/textures/");
//Scene scene("./res/", "cornell-box.obj", "./res/textures/");
//Scene scene("./res/", "cards.obj", "./res/textures/");
Camera camera({interactive_width, interactive_height}, {aspect_width <= aspect_height ? sensor_size :  sensor_size * aspect_width / aspect_height,  aspect_height <= aspect_width ? sensor_size : sensor_size * aspect_height / aspect_width }, 50.0f, 1.4f);
glm::vec3 up(0.0f, 1.0f, 0.0f);
PathTracer path_tracer(&scene, &camera);
std::string dng_path = "./output/";
std::string dng_name = "out.dng";

float camera_rotation = 0.0f;
float camera_inclination = 0.0f;
float camera_focal_distance = 5.0f;
glm::vec3 camera_position(0.0f, 0.0f, 2.0f);

bool key_state[256];
std::chrono::steady_clock::time_point key_press_time[256];
uint key_press_duration[256];

float exp_comp = 0.0f;
float focal_length = 50.0f;
int aperature_index = 6;

bool reset_accumulation = false;
bool focus = false;
glm::vec2 mouse_delta(0.0f);

enum RenderStates
{
	INTERACTIVE,
	PREVIEW,
	RENDER,
	COMPLETE,
};
uint render_state = INTERACTIVE;
uint interactive_mode{PathTracer::CAST};

uint8_t frame_buffer[final_size * 4];

using namespace std::chrono_literals;
std::chrono::steady_clock::time_point frame_start;

tbb::task_group render_thread;
std::atomic_bool render_done{true};

GLint gl_shader_program;
GLuint gl_render_texture_id;
static void display_framebuffer(bool gen_mip = true)
{
	glBindTexture(GL_TEXTURE_2D, gl_render_texture_id);
	glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, camera.res.x, camera.res.y, 0, GL_RGBA, GL_UNSIGNED_BYTE, frame_buffer);
	if(gen_mip) glGenerateMipmap(GL_TEXTURE_2D);
	glBindTexture(GL_TEXTURE_2D, 0);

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

void key_down(unsigned char key, int x, int y)
{
	if(key == 27)
	{
		if(render_state == INTERACTIVE)
		{
			if(glutGetWindow()) glutDestroyWindow(glutGetWindow());
		}
		else
		{
			render_thread.cancel();
			render_thread.wait();
			render_state = INTERACTIVE;
		}
	}
	if(key == 13)
	{
		if(render_state == INTERACTIVE) render_state = PREVIEW;
		if(render_state == COMPLETE)
		{
			//save to file
			camera.save_frame_buffer(dng_path + dng_name);
			render_state = INTERACTIVE;
		}
	}
	if(key == 'f')
	{
		focus = !focus;
		if(focus)
		{
			glutWarpPointer(interactive_width / 2, interactive_height / 2);
			glutSetCursor(GLUT_CURSOR_NONE);
		}
		else
		{
			glutSetCursor(GLUT_CURSOR_INHERIT);
		}
	}
	if(key > '0' && key <= '9')
	{
		reset_accumulation = true;
		interactive_mode = (key - '1') % PathTracer::NUM_MODES;
	}

	if(!key_state[key])
	{
		key_press_time[key] = std::chrono::high_resolution_clock::now();
		key_state[key] = true;
	}
}

void key_up(unsigned char key, int x, int y)
{
	key_press_duration[key] += std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::high_resolution_clock::now() - key_press_time[key]).count();
	key_state[key] = false;
}

void mouse_input(int button, int state, int x, int y)
{
	if(button == GLUT_LEFT_BUTTON && state == 0)
	{
		Ray ray;
		if(focus) ray = camera.generate_ray({interactive_width / 2, interactive_height / 2});
		else      ray = camera.generate_ray({x, y});
		Hit hit; hit.t = ray.t_max;
		scene.intersect(ray, hit);
		camera_focal_distance = hit.t;
		reset_accumulation = true;
	}

	if(button == GLUT_RIGHT_BUTTON && state == 0)
	{
		//auto exposure
	}
}

void cursor_movment(int x, int y)
{
	if(focus)
	{
		glm::vec2 center(interactive_width / 2, interactive_height / 2);
		glm::vec2 mouse_pos = glm::vec2(x, y);
		mouse_delta += mouse_pos - center;
		glutWarpPointer(interactive_width / 2, interactive_height / 2);
	}
}

void mouse_wheel(int button, int dir, int x, int y)
{
	if(key_state['x'])
	{
		reset_accumulation = true;
		aperature_index += dir;
		aperature_index = glm::clamp(aperature_index, -1, 10);
	}
	else if(key_state['e'])
	{
		reset_accumulation = true;
		exp_comp += 0.333333f * dir;
	}
	else if (key_state['q'])
	{
		if (dir > 0 && samples < 4096) samples *= 2;
		if (dir < 0 && samples > 1)    samples /= 2;
	}
	else
	{
		reset_accumulation = true;
		focal_length += dir;
		focal_length = std::max(16.0f, focal_length);
	}
}

void update()
{
	glutPostRedisplay();
}

void draw()
{
	if(render_state == INTERACTIVE)
	{	
		auto now = std::chrono::high_resolution_clock::now();
		auto frame_time = std::chrono::duration_cast<std::chrono::microseconds>(now - frame_start);
		frame_start = now;
		float frame_seconds = static_cast<float>(frame_time.count()) / 1'000'000.0f;

		for(uint i = 0; i < 256; ++i)
		{
			if(key_state[i])
			{
				key_press_duration[i] += std::chrono::duration_cast<std::chrono::microseconds>(now - key_press_time[i]).count();
				key_press_time[i] = now;
			}
		}

		//update camera
		glm::vec3 foward = glm::normalize(glm::vec3(sin(camera_rotation) * cos(camera_inclination), -sin(camera_inclination), -cos(camera_rotation) * cos(camera_inclination)));
		glm::vec3 right = glm::normalize(glm::cross(foward, up));
		glm::vec3 camera_movment(0.0f);
		if(key_press_duration['w']) camera_movment += foward * (float)key_press_duration['w'];
		if(key_press_duration['s']) camera_movment -= foward * (float)key_press_duration['s'];
		if(key_press_duration['d']) camera_movment += right * (float)key_press_duration['d'];
		if(key_press_duration['a']) camera_movment -= right * (float)key_press_duration['a'];
		if(key_press_duration[' ']) camera_movment += up * (float)key_press_duration[' '];
		if(key_press_duration['c']) camera_movment -= up * (float)key_press_duration['c'];
		if(glm::length(camera_movment) > 0.0f) reset_accumulation = true;
		camera_position += camera_movment * 1e-5f;

		for(uint i = 0; i < 256; ++i)
			key_press_duration[i] = 0;

		if(glm::length2(mouse_delta) > 0.0f) reset_accumulation = true;
		mouse_delta /= (32.0f * focal_length);
		camera_rotation += mouse_delta.x;
		camera_inclination += mouse_delta.y;
		camera_inclination = glm::clamp(camera_inclination, PI_F * -0.49f, PI_F * 0.49f);
		mouse_delta = glm::vec3(0.0f);

		camera.set_sensor_res({interactive_width, interactive_height});
		camera.look_at(camera_position, camera_position + foward * camera_focal_distance, up);
		camera.set_aperature(powf(2.0f, aperature_index * 0.5f));
		camera.set_focal_length(focal_length);
		camera.set_exp(exp_comp);
		path_tracer.max_bounces = 2;
		path_tracer.samples_per_pixel = 1;
		if(reset_accumulation)
		{
			path_tracer.frames_accumulated = 0;
			reset_accumulation = false;
		}

		path_tracer.render(interactive_mode, frame_buffer);

		char buffer[2048];
		sprintf_s(buffer, "[ %0.0fmm | f%0.1f | %+0.1f ]    [ %s | %ds ]    [ %df | %0.2ffps | %0.2fms ]", 
			focal_length, powf(2.0f, aperature_index * 0.5f), exp_comp,
			mode_name[interactive_mode].c_str(), samples,
			path_tracer.frames_accumulated, 1.0f / frame_seconds, frame_seconds * 1000.0f);
		glutSetWindowTitle(buffer);
	}
	else if(render_state == PREVIEW)
	{
		render_thread.wait();	

		path_tracer.max_bounces = max_bounces;
		path_tracer.samples_per_pixel = samples;

		camera.set_sensor_res({final_width, final_height});
		path_tracer.render(PathTracer::CAST, frame_buffer);
		
		dng_name = "prometheus_" + std::to_string(::time(NULL)) + ".dng";

		frame_start = std::chrono::high_resolution_clock::now();
		render_done = false;
		render_thread.run([] 
		{
			path_tracer.frames_accumulated = 0;
			path_tracer.render(PathTracer::BPT, frame_buffer); 
			render_done = true;
		});

		render_state = RENDER;
	}
	else if (render_state == RENDER)
	{
		if(render_done)
		{
			render_thread.wait();
			auto time = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::high_resolution_clock::now() - frame_start);
			float seconds = static_cast<float>(time.count()) / 1000.0f;
			uint64_t rays = path_tracer.rays_traced;
			float rays_per_second = static_cast<float>(rays) / seconds;
			printf("%s: %0.3fs\n", dng_name.c_str(), seconds);
			//camera.save_frame_buffer(dng_path + dng_name);
			render_state = COMPLETE;
		}

		char buffer[2048];
		float progress = (float)path_tracer.tiles_rendered * PathTracer::Tile::SIZE / camera.res.x / camera.res.y;
		sprintf_s(buffer, "[ %0.0fmm | f%0.1f | %+0.1f ]    [ %s | %ds]    [ %0.2f%% ]",
			focal_length, powf(2.0f, aperature_index * 0.5f), exp_comp,
			mode_name[PathTracer::BPT].c_str(), samples,
			100.0f * progress);
		glutSetWindowTitle(buffer);

		std::this_thread::sleep_for(std::chrono::milliseconds(32));
	}
	else if(render_state == COMPLETE)
	{
		camera.set_exp(exp_comp);
		camera.copy_frame_buffer(frame_buffer);

		char buffer[2048];
		float progress = (float)path_tracer.tiles_rendered * PathTracer::Tile::SIZE / camera.res.x / camera.res.y;
		sprintf_s(buffer, "[ %0.0fmm | f%0.1f | %+0.1f ]    [ %s | %ds ]    [ %0.2f%% ]",
			focal_length, powf(2.0f, aperature_index * 0.5f), exp_comp,
			mode_name[PathTracer::BPT].c_str(), samples,
			100.0f);
		glutSetWindowTitle(buffer);
	}
	display_framebuffer();
}

void initalize_renderer()
{
	//opengl render texture
	glGenTextures(1, &gl_render_texture_id);
	glBindTexture(GL_TEXTURE_2D, gl_render_texture_id);
	glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, interactive_width, interactive_height, 0, GL_RGBA, GL_UNSIGNED_BYTE, frame_buffer);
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

	printf("\n");
}

void uninitalize_renderer()
{
	glDeleteTextures(1, &gl_render_texture_id);
	glDeleteShader(gl_shader_program);
}


int main(int argc, char* argv[])
{
	tbb::task_arena::constraints arena_constraints;
	//arena_constraints.set_max_concurrency(18);
	//arena_constraints.set_max_threads_per_core(1);
	//arena_constraints.set_core_type(tbb::info::core_types().back());

	tbb::task_arena(arena_constraints).execute([&]
	{
		glutInit(&argc, argv);
		glutSetOption(GLUT_ACTION_ON_WINDOW_CLOSE, GLUT_ACTION_GLUTMAINLOOP_RETURNS);
		glutInitDisplayMode(GLUT_RGBA | GLUT_DOUBLE);
		glutInitWindowSize(interactive_width, interactive_height);
		glutCreateWindow("Prometheus");

		glViewport(0, 0, interactive_width, interactive_height);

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
		glutPassiveMotionFunc(cursor_movment);
		glutIdleFunc(update);
		glutDisplayFunc(draw);

		initalize_renderer();
		glutMainLoop();
		uninitalize_renderer();
	});

	return 0;
}