import os, sys, tempfile, unittest
sys.path.insert(0, os.path.dirname(__file__))
import check_refs

A = ["l1", "l2", "l3", "l4", "l5"]
SECS = ["Konsep", "Matematika", "Bedah kode", "Setting terkait", "Yang dicek di firmware Anda"]


class T(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.TemporaryDirectory()
        self.src = os.path.join(self.d.name, "src")
        self.cfg = os.path.join(self.d.name, "cfg")
        os.makedirs(self.src)
        os.makedirs(self.cfg)
        with open(os.path.join(self.src, "a.c"), "w") as f:
            f.write("\n".join(A) + "\n")
        with open(os.path.join(self.cfg, "c.js"), "w") as f:
            f.write("x\ny\n")

    def tearDown(self):
        self.d.cleanup()

    def run_md(self, text, name="09-x.md"):
        p = os.path.join(self.d.name, name)
        with open(p, "w") as f:
            f.write(text)
        return check_refs.check([p], self.src, self.cfg)

    def rules(self, text, name="09-x.md"):
        return [e.split(": ")[1].split(" ")[0] for e in self.run_md(text, name)
                if "units-hint" not in e]

    def test_good_inline(self):
        self.assertEqual(self.run_md("see `a.c:3`\n"), [])

    def test_range(self):
        self.assertEqual(self.rules("`a.c:9`\n"), ["ref-range"])

    def test_missing(self):
        self.assertEqual(self.rules("`b.c:1`\n"), ["ref-missing"])

    def test_configurator_prefix(self):
        self.assertEqual(self.run_md("`configurator/c.js:2`\n"), [])
        self.assertEqual(self.rules("`configurator/c.js:3`\n"), ["ref-range"])

    def test_quote_ok_and_mismatch(self):
        ok = "```c\n// a.c:2-3\nl2\nl3  \n```\n"
        self.assertEqual(self.run_md(ok), [])
        self.assertEqual(self.rules(ok.replace("l3", "lX")), ["quote-mismatch"])

    def test_quote_single_line(self):
        self.assertEqual(self.run_md("```c\n// a.c:2\nl2\n```\n"), [])

    def test_inline_in_code_ignored(self):
        self.assertEqual(self.run_md("```c\nint x = b.c:1;\n```\n"), [])

    def test_quote_too_long(self):
        with open(os.path.join(self.src, "big.c"), "w") as f:
            f.write("\n".join(f"n{i}" for i in range(50)) + "\n")
        body = "\n".join(f"n{i}" for i in range(41))
        self.assertEqual(self.rules(f"```c\n// big.c:1-41\n{body}\n```\n"), ["quote-too-long"])

    def test_sections(self):
        good = "".join(f"## {s}\n" for s in SECS)
        bad = "".join(f"## {s}\n" for s in reversed(SECS))
        self.assertEqual(self.run_md(good, "03-x.md"), [])
        self.assertEqual(self.rules(bad, "03-x.md"), ["sections"])
        self.assertEqual(self.run_md("", "09-x.md"), [])

    def test_hash_in_code_not_h2(self):
        good = "".join(f"## {s}\n" for s in SECS) + "```c\n## nope\n```\n"
        self.assertEqual(self.run_md(good, "03-x.md"), [])

    def test_units_hint_is_warning(self):
        for t in ("Set P=40 here.\n", "rate 200 saja\n", "gain P 40\n"):
            errs = self.run_md(t)
            self.assertTrue(any("units-hint" in e for e in errs), t)
            self.assertEqual(check_refs.errors_only(errs), [])

    def test_units_hint_quiet_with_unit(self):
        for t in ("rate 200 deg/s\n", "P=40 (tanpa satuan)\n", "D=20 %\n", "tidak ada angka\n"):
            self.assertEqual(self.run_md(t), [], t)

    def test_indented_fence_checked(self):
        bad = "- item\n\n  ```c\n  // a.c:2-3\n  l2\n  lX\n  ```\n"
        self.assertEqual(self.rules(bad), ["quote-mismatch"])
        ok = "- item\n\n  ```c\n  // a.c:2-3\n  l2\n  l3\n  ```\n"
        self.assertEqual(self.run_md(ok), [])

    def test_tilde_fence_checked(self):
        self.assertEqual(self.rules("~~~c\n// a.c:2\nWRONG\n~~~\n"), ["quote-mismatch"])

    def test_indented_fence_hides_h2(self):
        good = "".join(f"## {s}\n" for s in SECS) + "  ```c\n## nope\n  ```\n"
        self.assertEqual(self.run_md(good, "03-x.md"), [])

    def test_malformed_header(self):
        for h in ("// a.c:2 - 3", "/* a.c:2 */"):
            self.assertEqual(self.rules(f"```c\n{h}\nl2\n```\n"), ["quote-header"], h)

    def test_unclosed_fence(self):
        self.assertEqual(self.rules("```c\n// a.c:2\nl2\n"), ["fence-unclosed"])


if __name__ == "__main__":
    unittest.main()
