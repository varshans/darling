/* SPDX-License-Identifier: GPL-3.0-only */
#include "cfm_main.h"

#include <string.h>

#include "cfm_file.h"
#include "cfm_initblock.h"
#include "cfm_resfork.h"
#include "cfm_run.h"
#include "classic_launch.h"

static int fail(FILE *err, const char *path, const char *what)
{
	fprintf(err, "LaunchCFMApp: %s: %s\n", path, what);
	return 1;
}

static int fail_error(FILE *err, const char *path, const struct cfm_error *e)
{
	char msg[400];

	cfm_error_message(e, msg, sizeof msg);
	return fail(err, path, msg);
}

static int is_pef(const struct cfm_file *file)
{
	return file->length >= 8 && memcmp(file->data, "Joy!peff", 8) == 0;
}

int cfm_main(int argc, char **argv, const struct cfm_host *host, FILE *err)
{
	const char *path, *base;
	struct cfm_file file, container;
	struct classic_ppc_range ppc = { 0 };
	struct cfm_fragment fragment;
	struct cfm_error e;
	char msg[200], sysmsg[200];
	uint8_t *block;
	uint32_t block_address, result;
	int loaded, status;
	enum cfm_resfork_status sysres;

	if (argc != 2) {
		fprintf(err, "usage: LaunchCFMApp <file.pef>\n");
		return 2;
	}
	path = argv[1];
	loaded = cfm_file_load_application(path, host, &file, msg, sizeof msg);
	if (!loaded && !file.regular)
		return fail(err, path, msg);
	/* Darling's System resources go into the chain first, so that the application's own file, opened after it, is above it and
	   is the current one, as the System file was after every application's file */
	sysmsg[0] = '\0';
	sysres = cfm_system_resources_open(CFM_SYSTEM_RESOURCES_PATH, host, sysmsg, sizeof sysmsg);
	if (sysres == CFM_RESFORK_FAILED)
		return fail(err, path, sysmsg);
	if (sysmsg[0] != '\0')
		fprintf(err, "LaunchCFMApp: %s: warning: no System resources: %s\n", path, sysmsg);
	/* a regular file whose data fork is not a PEF container (a classic CODE application's is empty, bare or in MacBinary) goes to
	   the classic back end's kind check. A PEF container, CFM-68K ones included, stays here. */
	container = file;
	if (!loaded || !is_pef(&file)) {
		status = classic_launch(path, file.wrapped ? &file : NULL, host, err, &ppc);
		if (status != CLASSIC_LAUNCH_NOT_CLASSIC)
			return status;
		if (!loaded)
			return fail(err, path, msg);
		if (ppc.found) {
			/* Keep file intact for MacBinary metadata, the resource fork and
			   screen setup. Bound both the PEF reader and the init block. */
			if (ppc.offset >= file.length || ppc.length > file.length - ppc.offset)
				return fail(err, path, "cfrg 0 application outside the data fork");
			container.data += ppc.offset;
			container.address += ppc.offset;
			container.length = ppc.length ? ppc.length : file.length - ppc.offset;
			if (container.length < 12 || memcmp(container.data, "Joy!peffpwpc", 12) != 0)
				return fail(err, path, "cfrg 0 application is not a PowerPC PEF");
		} else if (!file.wrapped)
			return fail(err, path, "neither a PEF container nor a MacBinary file");
	}
	if (cfm_prepare(container.data, container.length, host, &fragment, &e) != CFM_OK)
		return fail_error(err, path, &e);
	if (cfm_resfork_open(path, &file, host, msg, sizeof msg) == CFM_RESFORK_FAILED)
		return fail(err, path, msg);
	if (!host->map(host->ctx, CFM_PAGE_SIZE, &block, &block_address))
		return fail(err, path, "cannot map memory for the fragment initialization block");
	base = strrchr(path, '/');
	cfm_init_block_fill(block, block_address, container.address, (uint32_t)container.length, base != NULL ? base + 1 : path);
	if (!classic_process_lowmem(path, host, err))
		return 1;
	classic_process_screen(path, &file, host);
	cfm_host_window_ports_on_screen(host);
	cfm_host_classic_pixels(host);
	if (cfm_run(&fragment, host, block_address, &result, &e) != CFM_OK)
		return fail_error(err, path, &e);
	return (int)result;
}
