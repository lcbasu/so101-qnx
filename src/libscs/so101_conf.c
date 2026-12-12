/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "so101_conf.h"

#include "so101_text.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

static bool blank_or_comment(const char *s, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		if (s[i] == '#')
			return true;
		if (s[i] != ' ' && s[i] != '\t' && s[i] != '\r')
			return false;
	}
	return true;
}

int so101_conf_parse(const char *text, size_t n,
		     struct so101_limits lim[SO101_NJOINT], char *err,
		     size_t errlen)
{
	bool seen_joint[SO101_NJOINT] = { false };
	const char *s = text, *end = text + n;
	unsigned line = 0;

	while (s < end) {
		const char *eol = memchr(s, '\n', (size_t)(end - s));
		size_t len = eol ? (size_t)(eol - s) : (size_t)(end - s);
		const char *name = s, *rest;
		char joint[SO101_JOINT_NAME_MAX];
		size_t nlen = 0;
		struct so101_limits l = { 0 };
		unsigned seen;
		const char *why;
		int j;

		line++;
		s += len + (eol ? 1 : 0);
		if (blank_or_comment(name, len))
			continue;
		while (len > 0 && (*name == ' ' || *name == '\t')) {
			name++;
			len--;
		}
		while (nlen < len && name[nlen] != ' ' && name[nlen] != '\t')
			nlen++;
		if (nlen >= sizeof joint) {
			snprintf(err, errlen, "line %u: joint name too long",
				 line);
			return -1;
		}
		memcpy(joint, name, nlen);
		joint[nlen] = '\0';
		j = so101_joint_index(joint);
		if (j < 0) {
			snprintf(err, errlen,
				 "line %u: unknown joint '%s' (use shoulder_pan, "
				 "shoulder_lift, elbow_flex, wrist_flex, "
				 "wrist_roll, gripper)",
				 line, joint);
			return -1;
		}
		if (seen_joint[j]) {
			snprintf(err, errlen, "line %u: %s appears twice", line,
				 joint);
			return -1;
		}
		rest = name + nlen;
		why = so101_parse_limits(rest, len - nlen, &l, &seen);
		if (!why && seen != SO101_LIM_ALL)
			why = "every key is required: min max speed accel "
			      "rest hold";
		if (!why)
			why = so101_limits_check(&l);
		if (why) {
			snprintf(err, errlen, "line %u (%s): %s", line, joint,
				 why);
			return -1;
		}
		lim[j] = l;
		seen_joint[j] = true;
	}
	for (int j = 0; j < SO101_NJOINT; j++) {
		if (!seen_joint[j]) {
			snprintf(err, errlen, "no line for joint %s",
				 so101_joints[j].name);
			return -1;
		}
	}
	return 0;
}
