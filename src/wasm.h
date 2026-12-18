#pragma once
#include <stddef.h>
#include <stdint.h>

/* Make a function callable from JS as instance.exports.<name>. */
#define EXPORT(name) __attribute__((export_name(#name)))
/* Declare a function provided by JS as imports.env.<name>. */
#define IMPORT(name) __attribute__((import_module("env"), import_name(#name)))
