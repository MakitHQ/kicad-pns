/*
 * Minimal dynamic Python 3.12 launcher for kicad-headless.
 *
 * Dynamically links the bundled libpython3.12.dylib shared with _pcbnew.kiface
 * and libkicommon so `import pcbnew` runs inside a single Python runtime with
 * zero double-interpreter crashes and zero host PYTHONHOME leakage.
 *
 * Licensed under GNU GPL v3.0 or later.
 */

#define PY_SSIZE_T_CLEAN
#include <Python.h>

#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#ifdef __APPLE__
#include <mach-o/dyld.h>
#endif

static int path_exists(const char* path)
{
    struct stat st;
    return stat(path, &st) == 0;
}

static int append_wide_path(PyWideStringList* list, const char* utf8_path)
{
    wchar_t* wpath = Py_DecodeLocale(utf8_path, NULL);
    if (!wpath)
        return -1;
    PyStatus st = PyWideStringList_Append(list, wpath);
    PyMem_RawFree(wpath);
    return PyStatus_Exception(st) ? -1 : 0;
}

static int resolve_exe_path(char* out, size_t out_size)
{
#ifdef __APPLE__
    uint32_t size = (uint32_t)out_size;
    char raw[PATH_MAX];
    uint32_t raw_size = (uint32_t)sizeof(raw);
    if (_NSGetExecutablePath(raw, &raw_size) != 0)
        return -1;
    char resolved[PATH_MAX];
    if (!realpath(raw, resolved))
        return -1;
    if (strlen(resolved) + 1 > out_size)
        return -1;
    strcpy(out, resolved);
    (void)size;
    return 0;
#else
    ssize_t len = readlink("/proc/self/exe", out, out_size - 1);
    if (len < 0)
        return -1;
    out[len] = '\0';
    return 0;
#endif
}

static int dirname_inplace(char* path)
{
    char* slash = strrchr(path, '/');
    if (!slash)
        return -1;
    if (slash == path)
        slash[1] = '\0';
    else
        *slash = '\0';
    return 0;
}

int main(int argc, char** argv)
{
    char exe_path[PATH_MAX];
    char contents_dir[PATH_MAX];
    char python_root[PATH_MAX];
    char stdlib_zip[PATH_MAX];
    char dynload_dir[PATH_MAX];
    char site_dir[PATH_MAX];

    if (resolve_exe_path(exe_path, sizeof(exe_path)) != 0)
        return Py_BytesMain(argc, argv);

    /* Expect <root>/Contents/MacOS/kicad-python -> <root>/Contents */
    snprintf(contents_dir, sizeof(contents_dir), "%s", exe_path);
    if (dirname_inplace(contents_dir) != 0 || dirname_inplace(contents_dir) != 0)
        return Py_BytesMain(argc, argv);

    snprintf(python_root, sizeof(python_root), "%s/Python", contents_dir);
    snprintf(stdlib_zip, sizeof(stdlib_zip), "%s/lib/python312.zip", python_root);
    snprintf(dynload_dir, sizeof(dynload_dir), "%s/lib/lib-dynload", python_root);
    snprintf(site_dir, sizeof(site_dir), "%s/site-packages", python_root);

    if (!path_exists(stdlib_zip))
    {
        /* Dev/build-tree fallback when Contents/Python is not staged yet. */
        return Py_BytesMain(argc, argv);
    }

    /* Capture optional caller PYTHONPATH before isolating from host PYTHONHOME. */
    const char* env_pythonpath = getenv("PYTHONPATH");
    char* pythonpath_copy = (env_pythonpath && env_pythonpath[0] != '\0')
        ? strdup(env_pythonpath)
        : NULL;

    PyPreConfig preconfig;
    PyPreConfig_InitPythonConfig(&preconfig);
    preconfig.use_environment = 0;
    preconfig.utf8_mode = 1;
    PyStatus status = Py_PreInitialize(&preconfig);
    if (PyStatus_Exception(status))
    {
        free(pythonpath_copy);
        Py_ExitStatusException(status);
    }

    PyConfig config;
    PyConfig_InitPythonConfig(&config);
    config.parse_argv = 1;
    config.use_environment = 0;
    config.user_site_directory = 0;
    config.safe_path = 0;
    config.module_search_paths_set = 1;

    status = PyConfig_SetBytesArgv(&config, argc, argv);
    if (PyStatus_Exception(status))
        goto fail;

    status = PyConfig_SetBytesString(&config, &config.program_name, argv[0]);
    if (PyStatus_Exception(status))
        goto fail;

    status = PyConfig_SetBytesString(&config, &config.executable, exe_path);
    if (PyStatus_Exception(status))
        goto fail;

    status = PyConfig_SetBytesString(&config, &config.home, python_root);
    if (PyStatus_Exception(status))
        goto fail;

    if (append_wide_path(&config.module_search_paths, stdlib_zip) != 0 ||
        append_wide_path(&config.module_search_paths, dynload_dir) != 0 ||
        append_wide_path(&config.module_search_paths, site_dir) != 0)
    {
        status = PyStatus_Error("failed to configure bundled Python search paths");
        goto fail;
    }

    if (pythonpath_copy)
    {
        char* saveptr = NULL;
        for (char* tok = strtok_r(pythonpath_copy, ":", &saveptr);
             tok != NULL;
             tok = strtok_r(NULL, ":", &saveptr))
        {
            if (tok[0] != '\0' && append_wide_path(&config.module_search_paths, tok) != 0)
            {
                status = PyStatus_Error("failed to append PYTHONPATH entry");
                goto fail;
            }
        }
        free(pythonpath_copy);
        pythonpath_copy = NULL;
    }

    status = Py_InitializeFromConfig(&config);
    if (PyStatus_Exception(status))
        goto fail;

    PyConfig_Clear(&config);
    return Py_RunMain();

fail:
    free(pythonpath_copy);
    PyConfig_Clear(&config);
    if (PyStatus_IsExit(status))
        return status.exitcode;
    Py_ExitStatusException(status);
}
