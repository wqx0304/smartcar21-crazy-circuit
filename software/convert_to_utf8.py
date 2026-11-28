import os

ROOT = r"d:\AURIX_Projects\workspace\S-Y"
SKIP_DIRS = {"Debug", ".git", ".ads"}
EXTENSIONS = {".c", ".h"}


def collect(root):
    to_convert = []
    skipped_utf8 = 0
    skipped_error = []

    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = [d for d in dirnames if d not in SKIP_DIRS]
        for fname in filenames:
            if os.path.splitext(fname)[1].lower() not in EXTENSIONS:
                continue
            fpath = os.path.join(dirpath, fname)
            with open(fpath, "rb") as f:
                raw = f.read()
            if not raw:
                continue
            try:
                raw.decode("utf-8")
                skipped_utf8 += 1
                continue
            except UnicodeDecodeError:
                pass
            try:
                raw.decode("gb18030")
                to_convert.append(fpath)
            except UnicodeDecodeError:
                skipped_error.append(fpath)

    return to_convert, skipped_utf8, skipped_error


def convert(files, root):
    for fpath in files:
        with open(fpath, "rb") as f:
            raw = f.read()
        text = raw.decode("gb18030")
        with open(fpath, "w", encoding="utf-8", newline="") as f:
            f.write(text)
        print(f"  OK  {os.path.relpath(fpath, root)}")
    print(f"\n{len(files)} files converted.")


def main():
    print(f"Scanning: {ROOT}\n")
    to_convert, skipped_utf8, skipped_error = collect(ROOT)

    print(f"Already UTF-8 / ASCII (skipped): {skipped_utf8}")

    if skipped_error:
        print(f"Cannot decode (skipped):")
        for f in skipped_error:
            print(f"  !! {os.path.relpath(f, ROOT)}")

    if not to_convert:
        print("\nNo files need conversion.")
        return

    print(f"\nWill convert ({len(to_convert)} files):")
    for f in to_convert:
        print(f"  {os.path.relpath(f, ROOT)}")

    print(f"\nTotal: {len(to_convert)} GBK files -> UTF-8")
    ans = input("Proceed? (yes / no): ").strip().lower()
    if ans == "yes":
        print()
        convert(to_convert, ROOT)
    else:
        print("Aborted, no files changed.")


if __name__ == "__main__":
    main()
