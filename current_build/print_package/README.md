# print_package: ready-to-slice files

**`D6_print_files.zip`** has the 12 D6 parts, numbered `01_…` to `12_…` as in [`../README.md`](../README.md#parts-to-print-12), each already laid flat in its print orientation, plus **`PRINT_SHEET.txt`** with the settings and notes for each part (bed size, supports, brim, which way up).

To rebuild the zip after a part changes:

```bash
python3 current_build/print_package/make_print_package.py
```

It reads the STLs from `../stl/`. The parts list is the `PARTS` table at the top of the script.
