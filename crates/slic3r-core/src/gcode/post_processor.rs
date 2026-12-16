//! Port of libslic3r/GCode/PostProcessor.{hpp,cpp} (OrcaSlicer v2.3.2).
//!
//! The user-configured post-processing script hook: after the G-code is
//! written, every line of the `post_process` option is executed as a shell
//! command with the G-code path appended as its last argument. The script is
//! expected to rewrite the file *in place*; it may additionally write a
//! `<path>.output_name` file containing a replacement output name.
//!
//! # Execution is opt-in
//!
//! This runs an arbitrary user-configured executable. A slicing *library* must
//! not spawn processes as a side effect of being called, so unlike upstream
//! the spawn here is gated: [`run_post_process_scripts`] performs every step
//! **except** the spawn unless the [`PostProcessOptions::allow_execution`] flag
//! is set by the caller. With the flag clear the function still validates the
//! config, makes the `.pp` copy, sets the environment, and reports the scripts
//! it *would* have run in [`PostProcessOutcome::scripts`]; nothing is executed.
//! The unit tests in this module never set the flag.
//!
//! Not ported:
//!
//! * The Win32 `run_script` path (`CommandLineToArgvW`, `quote_argv_winapi`,
//!   `execute_process_winapi`) and its `.pl` / `.bat` special cases. The POSIX
//!   path -- `$SHELL -c "<script> '<gcode>'"` -- is what is ported, and it is
//!   what [`spawn_script`] does on every platform. On Windows the shell is
//!   whatever `SHELL` names, falling back to `sh`.
//! * `Slic3r::I18N` message translation: the messages are the untranslated
//!   English originals.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use crate::libslic3r::SlicingError;
use crate::print_config::dynamic::ConfigBase;

/// Caller-supplied knobs for [`run_post_process_scripts`].
#[derive(Debug, Clone, Default)]
pub struct PostProcessOptions {
    /// `make_copy`: work on a `<src_path>.pp` copy rather than the file itself,
    /// so a memory-mapped original is not disturbed. The caller owns the copy.
    pub make_copy: bool,
    /// One of `"File"`, `"PrusaLink"`, `"Repetier"`, `"SL1Host"`, `"OctoPrint"`,
    /// `"FlashAir"`, `"Duet"`, `"AstroBox"`, ... Passed to the script as
    /// `SLIC3R_PP_HOST`. Upstream's default at the two-argument overload is
    /// `"File"`.
    pub host: String,
    /// **Opt-in switch with no upstream counterpart.** Only when this is `true`
    /// is a process actually spawned. See the module docs.
    pub allow_execution: bool,
}

impl PostProcessOptions {
    /// The shape of upstream's two-argument `run_post_process_scripts(src_path,
    /// config)` inline overload: no copy, host `"File"`. Execution still has to
    /// be opted into separately.
    pub fn for_file() -> Self {
        Self {
            make_copy: false,
            host: "File".to_string(),
            allow_execution: false,
        }
    }
}

/// What [`run_post_process_scripts`] did.
#[derive(Debug, Clone, Default)]
pub struct PostProcessOutcome {
    /// `false` when no post-processing script was defined -- upstream's `false`
    /// return.
    pub ran: bool,
    /// Upstream writes the possibly-changed path back through the `src_path`
    /// reference; it is returned here instead.
    pub src_path: PathBuf,
    /// Upstream writes the possibly-changed name back through the `output_name`
    /// reference; it is returned here instead.
    pub output_name: String,
    /// The script command lines, in the order they were (or would have been)
    /// executed.
    pub scripts: Vec<String>,
    /// The environment `config.setenv_()` plus the three `SLIC3R_PP_*` keys
    /// would set. Returned rather than pushed into the process environment: a
    /// library that mutates the global environment is not thread safe, and
    /// `std::env::set_var` is `unsafe` from Rust 2024 on for exactly that
    /// reason. [`spawn_script`] applies it to the child only.
    pub env: BTreeMap<String, String>,
    /// `true` when the spawn was skipped because `allow_execution` was clear.
    pub execution_skipped: bool,
}

/// `ConfigBase::setenv_()`: every option key, prefixed with `SLIC3R_` and
/// upper-cased, mapped to its serialized value.
///
/// Quirk preserved: upstream upper-cases with `c >= 'a' && c <= 'z'` on the
/// raw `char`, i.e. ASCII only, and leaves everything else -- including the
/// `SLIC3R_` prefix it just wrote -- alone. `to_ascii_uppercase` matches that.
/// Options whose serialization fails are skipped rather than aborting; upstream
/// would pass the exception up out of `opt_serialize`.
pub fn setenv_map<C: ConfigBase + ?Sized>(config: &C) -> BTreeMap<String, String> {
    let mut out = BTreeMap::new();
    for key in config.keys() {
        let Ok(value) = config.opt_serialize(&key) else {
            continue;
        };
        let mut envname = format!("SLIC3R_{key}");
        envname = envname
            .chars()
            .map(|c| {
                if c.is_ascii_lowercase() {
                    c.to_ascii_uppercase()
                } else {
                    c
                }
            })
            .collect();
        out.insert(envname, value);
    }
    out
}

/// `run_post_process_scripts(src_path, make_copy, host, output_name, config)`.
///
/// Returns `Ok(outcome)` with `outcome.ran == false` when the `post_process`
/// option is missing or empty (upstream's `return false`), and an error where
/// upstream throws `Slic3r::RuntimeError`. The temporary copy and the
/// `.output_name` file are cleaned up on every error path, exactly as
/// upstream's `catch (...) { remove_output_name_file(); delete_copy(); throw; }`
/// does.
pub fn run_post_process_scripts<C: ConfigBase + ?Sized>(
    src_path: &Path,
    output_name: &str,
    config: &C,
    options: &PostProcessOptions,
) -> Result<PostProcessOutcome, SlicingError> {
    let script_values: Vec<String> = match config.option("post_process") {
        Some(crate::config::ConfigOption::Strings(v)) => v.clone(),
        // Likely running in SLA mode, or no post-processing script.
        _ => return Ok(no_scripts(src_path, output_name)),
    };
    if script_values.is_empty() {
        return Ok(no_scripts(src_path, output_name));
    }

    let path: PathBuf = if options.make_copy {
        // Don't run the post-processing script on the input file, it will be
        // memory mapped by the G-code viewer. Make a copy.
        let mut p = src_path.as_os_str().to_os_string();
        p.push(".pp");
        let p = PathBuf::from(p);
        // First delete an old file if it exists. Upstream logs and carries on
        // when the delete fails.
        if p.exists() {
            let _ = std::fs::remove_file(&p);
        }
        // Second, make a copy.
        std::fs::copy(src_path, &p).map_err(|e| {
            SlicingError::Io(format!(
                "Failed making a temporary copy of G-code file {}\
                 before running a post-processing script: {e}",
                src_path.display()
            ))
        })?;
        p
    } else {
        src_path.to_path_buf()
    };

    let delete_copy = || {
        if options.make_copy && path.exists() {
            let _ = std::fs::remove_file(&path);
        }
    };

    if !path.exists() {
        delete_copy();
        return Err(SlicingError::Io(
            "Post-processor can't find exported gcode file".to_string(),
        ));
    }

    // Store the print configuration into the (child) environment, plus the
    // target host and the final file name.
    let mut env = setenv_map(config);
    env.insert("SLIC3R_PP_HOST".to_string(), options.host.clone());
    env.insert("SLIC3R_PP_OUTPUT_NAME".to_string(), output_name.to_string());

    // The optional file the script may create to rename the output.
    let path_output_name = {
        let mut p = path.as_os_str().to_os_string();
        p.push(".output_name");
        PathBuf::from(p)
    };
    let remove_output_name_file = || {
        if path_output_name.exists() {
            let _ = std::fs::remove_file(&path_output_name);
        }
    };
    // Remove a stalled `path_output_name` from a previous run.
    remove_output_name_file();

    let mut outcome = PostProcessOutcome {
        ran: true,
        src_path: path.clone(),
        output_name: output_name.to_string(),
        scripts: Vec::new(),
        env,
        execution_skipped: !options.allow_execution,
    };

    let result = (|| -> Result<(), SlicingError> {
        for scripts in &script_values {
            // Upstream splits on `\r` and `\n` with `boost::is_any_of`, so a
            // CRLF pair yields one empty line between the two commands; the
            // `trim` + `empty` test below drops it.
            for script in scripts.split(['\r', '\n']) {
                let script = script.trim();
                if script.is_empty() {
                    continue;
                }
                outcome.scripts.push(script.to_string());
                if !options.allow_execution {
                    continue;
                }
                let (code, std_err) = spawn_script(script, &path, &outcome.env)?;
                if code != 0 {
                    return Err(SlicingError::Io(if std_err.is_empty() {
                        format!(
                            "Post-processing script {script} on file {} failed.\nError code: {code}",
                            path.display()
                        )
                    } else {
                        format!(
                            "Post-processing script {script} on file {} failed.\n\
                             Error code: {code}\nOutput:\n{std_err}",
                            path.display()
                        )
                    }));
                }
                if !path.exists() {
                    return Err(SlicingError::Io(format!(
                        "Post-processing script {script} failed.\n\n\
                         The post-processing script is expected to change the G-code file {} \
                         in place, but the G-code file was deleted and likely saved under a \
                         new name.\nPlease adjust the post-processing script to change the \
                         G-code in place and consult the manual on how to optionally rename \
                         the post-processed G-code file.\n",
                        path.display()
                    )));
                }
            }
        }
        if path_output_name.exists() {
            let contents = std::fs::read_to_string(&path_output_name).map_err(|e| {
                SlicingError::Io(format!(
                    "run_post_process_scripts: Failed reading a file {} carrying the final \
                     name / path of a G-code file: {e}",
                    path_output_name.display()
                ))
            })?;
            // `std::getline`: the first line, without its terminator.
            let new_output_name = contents.lines().next().unwrap_or("").to_string();
            let new_output_name = resolve_output_name(&outcome.output_name, new_output_name, &options.host)?;
            outcome.output_name = new_output_name;
        }
        Ok(())
    })();

    if let Err(e) = result {
        remove_output_name_file();
        delete_copy();
        return Err(e);
    }
    if path_output_name.exists() {
        remove_output_name_file();
    }
    Ok(outcome)
}

/// The `host == "File"` branch of the `.output_name` handling: a bare filename
/// is resolved relative to the old output name's directory; anything else must
/// be an absolute path with a filename, and its parent must exist. For any
/// other host the name is taken verbatim.
fn resolve_output_name(
    output_name: &str,
    new_output_name: String,
    host: &str,
) -> Result<String, SlicingError> {
    if host != "File" {
        return Ok(new_output_name);
    }
    let op = Path::new(&new_output_name);
    let is_bare_filename =
        op.is_relative() && op.file_name().is_some() && op.parent().is_none_or(|p| p.as_os_str().is_empty());
    let resolved = if is_bare_filename {
        // Is this just a filename? Make it an absolute path.
        let outpath = Path::new(output_name).parent().unwrap_or(Path::new(""));
        outpath.join(op).to_string_lossy().into_owned()
    } else {
        if !op.is_absolute() || op.file_name().is_none() {
            return Err(SlicingError::Io(
                "Unable to parse desired new path from output name file".to_string(),
            ));
        }
        new_output_name
    };
    let parent = Path::new(&resolved).parent().unwrap_or(Path::new(""));
    if !parent.as_os_str().is_empty() && !parent.exists() {
        return Err(SlicingError::Io(format!(
            "Output directory does not exist: {}",
            parent.display()
        )));
    }
    Ok(resolved)
}

fn no_scripts(src_path: &Path, output_name: &str) -> PostProcessOutcome {
    PostProcessOutcome {
        ran: false,
        src_path: src_path.to_path_buf(),
        output_name: output_name.to_string(),
        scripts: Vec::new(),
        env: BTreeMap::new(),
        execution_skipped: false,
    }
}

/// `run_script(script, gcode, std_err)` -- the POSIX branch.
///
/// Runs `$SHELL -c "<script> '<gcode>'"` with the G-code path single-quoted
/// (an embedded `'` becomes `'\''`), captures stderr, and returns the exit
/// code. Reached only from [`run_post_process_scripts`] with
/// `allow_execution` set.
///
/// Quirk preserved: a child killed by a signal has no exit code; upstream's
/// `child.exit_code()` returns the raw wait status in that case. `-1` is
/// reported here, which is still non-zero and so still an error.
pub fn spawn_script(
    script: &str,
    gcode: &Path,
    env: &BTreeMap<String, String>,
) -> Result<(i32, String), SlicingError> {
    let shell = std::env::var("SHELL").unwrap_or_else(|_| "/bin/sh".to_string());

    // Quote and escape the G-code path argument.
    let mut command = String::from(script);
    command.push_str(" '");
    for c in gcode.to_string_lossy().chars() {
        if c == '\'' {
            command.push_str("'\\''");
        } else {
            command.push(c);
        }
    }
    command.push('\'');

    let mut cmd = std::process::Command::new(&shell);
    cmd.arg("-c").arg(&command);
    for (k, v) in env {
        cmd.env(k, v);
    }
    let out = cmd
        .output()
        .map_err(|e| SlicingError::Io(format!("Failed starting the script {script}: {e}")))?;
    let std_err = String::from_utf8_lossy(&out.stderr).into_owned();
    Ok((out.status.code().unwrap_or(-1), std_err))
}

/// `gcode_add_line_number(path, config)` (BBS): rewrites the file with an
/// `N<n> ` prefix on every line, when `gcode_add_line_number` is set.
///
/// Quirk preserved: upstream opens the file read/write, builds the whole new
/// text in memory, seeks back to 0 and writes over it *without truncating*.
/// Since every line only grows, the new text is never shorter and no trailing
/// garbage survives -- so a plain rewrite is equivalent. Upstream also returns
/// silently when the option is missing (it dereferences a null `opt`, which is
/// UB); this returns `Ok(false)` instead.
pub fn gcode_add_line_number<C: ConfigBase + ?Sized>(path: &Path, config: &C) -> Result<bool, SlicingError> {
    let enabled = matches!(
        config.option("gcode_add_line_number"),
        Some(crate::config::ConfigOption::Bool(true))
    );
    if !enabled || !path.exists() {
        return Ok(false);
    }
    let text = std::fs::read_to_string(path).map_err(|e| SlicingError::Io(e.to_string()))?;
    let mut new_gcode = String::with_capacity(text.len() + text.lines().count() * 8);
    for (i, line) in text.lines().enumerate() {
        new_gcode.push('N');
        new_gcode.push_str(&(i + 1).to_string());
        new_gcode.push(' ');
        new_gcode.push_str(line);
        new_gcode.push('\n');
    }
    std::fs::write(path, new_gcode.as_bytes()).map_err(|e| SlicingError::Io(e.to_string()))?;
    Ok(true)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::ConfigOption;
    use crate::print_config::dynamic::DynamicPrintConfig;

    fn tmp_dir() -> PathBuf {
        let d = std::env::temp_dir().join(format!(
            "slic3d_post_processor_{}_{:?}",
            std::process::id(),
            std::thread::current().id()
        ));
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn no_post_process_option_is_a_no_op() {
        let cfg = DynamicPrintConfig::new();
        let out = run_post_process_scripts(
            Path::new("nonexistent.gcode"),
            "nonexistent.gcode",
            &cfg,
            &PostProcessOptions::for_file(),
        )
        .unwrap();
        assert!(!out.ran);
        assert!(out.scripts.is_empty());
    }

    #[test]
    fn empty_post_process_list_is_a_no_op() {
        let mut cfg = DynamicPrintConfig::new();
        cfg.set_key_value("post_process", ConfigOption::Strings(Vec::new()));
        let out = run_post_process_scripts(
            Path::new("nonexistent.gcode"),
            "nonexistent.gcode",
            &cfg,
            &PostProcessOptions::for_file(),
        )
        .unwrap();
        assert!(!out.ran);
    }

    /// The scripts are collected, blank and whitespace-only lines dropped, and
    /// with `allow_execution` clear (the default) nothing is spawned.
    #[test]
    fn scripts_are_collected_but_not_executed_without_opt_in() {
        let dir = tmp_dir();
        let gcode = dir.join("collect.gcode");
        std::fs::write(&gcode, "G1 X0\n").unwrap();
        let mut cfg = DynamicPrintConfig::new();
        cfg.set_key_value(
            "post_process",
            ConfigOption::Strings(vec![
                "first.sh\n\n  \nsecond.sh".to_string(),
                "third.sh\r\nfourth.sh".to_string(),
            ]),
        );
        let out = run_post_process_scripts(
            &gcode,
            gcode.to_str().unwrap(),
            &cfg,
            &PostProcessOptions::for_file(),
        )
        .unwrap();
        assert!(out.ran);
        assert!(out.execution_skipped, "execution is opt-in");
        assert_eq!(
            out.scripts,
            vec!["first.sh", "second.sh", "third.sh", "fourth.sh"]
        );
        // The file is untouched: nothing ran.
        assert_eq!(std::fs::read_to_string(&gcode).unwrap(), "G1 X0\n");
        let _ = std::fs::remove_file(&gcode);
    }

    /// `make_copy` produces `<path>.pp` and reports it as the new `src_path`.
    #[test]
    fn make_copy_creates_a_pp_file() {
        let dir = tmp_dir();
        let gcode = dir.join("copy.gcode");
        std::fs::write(&gcode, "G1 X1\n").unwrap();
        let mut cfg = DynamicPrintConfig::new();
        cfg.set_key_value("post_process", ConfigOption::Strings(vec!["noop".into()]));
        let out = run_post_process_scripts(
            &gcode,
            gcode.to_str().unwrap(),
            &cfg,
            &PostProcessOptions {
                make_copy: true,
                host: "File".into(),
                allow_execution: false,
            },
        )
        .unwrap();
        assert!(out.src_path.exists());
        assert_eq!(out.src_path.extension().unwrap(), "pp");
        assert_eq!(std::fs::read_to_string(&out.src_path).unwrap(), "G1 X1\n");
        let _ = std::fs::remove_file(&out.src_path);
        let _ = std::fs::remove_file(&gcode);
    }

    #[test]
    fn setenv_map_prefixes_and_uppercases() {
        let mut cfg = DynamicPrintConfig::new();
        cfg.set_key_value("post_process", ConfigOption::Strings(vec!["a.sh".into()]));
        let env = setenv_map(&cfg);
        assert_eq!(env.get("SLIC3R_POST_PROCESS").map(String::as_str), Some("a.sh"));
    }

    #[test]
    fn gcode_add_line_number_prefixes_every_line() {
        let dir = tmp_dir();
        let gcode = dir.join("numbered.gcode");
        std::fs::write(&gcode, "G1 X0\nG1 X1\nG1 X2\n").unwrap();
        let mut cfg = DynamicPrintConfig::new();
        cfg.set_key_value("gcode_add_line_number", ConfigOption::Bool(true));
        assert!(gcode_add_line_number(&gcode, &cfg).unwrap());
        assert_eq!(
            std::fs::read_to_string(&gcode).unwrap(),
            "N1 G1 X0\nN2 G1 X1\nN3 G1 X2\n"
        );
        // Disabled -> untouched.
        cfg.set_key_value("gcode_add_line_number", ConfigOption::Bool(false));
        assert!(!gcode_add_line_number(&gcode, &cfg).unwrap());
        let _ = std::fs::remove_file(&gcode);
    }

    #[test]
    fn output_name_rejects_a_relative_path_with_a_directory() {
        let err = resolve_output_name("/tmp/a.gcode", "sub/dir/b.gcode".into(), "File");
        assert!(err.is_err(), "a relative path with a parent is rejected");
        // A non-"File" host takes the name verbatim.
        assert_eq!(
            resolve_output_name("/tmp/a.gcode", "sub/dir/b.gcode".into(), "OctoPrint").unwrap(),
            "sub/dir/b.gcode"
        );
    }
}
