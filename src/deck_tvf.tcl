# Vyges TVF runtime: the script commands a rule-deck script (`#! tvf` first line) calls, written for the
# Vyges deck reader. A script deck is a Tcl program; running it writes rule text, and that text is the deck.
# This file is run by tclsh with: DECK OUT. It runs DECK and writes one record per line to OUT:
#   T <tab> file <tab> line <tab> text     one line of emitted rule text, with the deck file and line that
#                                          emitted it
#   P <tab> file <tab> line <tab> message  a problem: something the run could not do as the deck asked
# Anything the deck writes with `puts` goes to stdout and is a transcript, not rule text.
#
# Semantics are taken from what the decks show (and the few public notes on the script form); no vendor
# manual text is used. Each command is described where it is defined.

namespace eval ::vyges_tvf {
    variable self [file normalize [info script]]
    variable out
    variable problems 0
}

# Where the deck command now running was written: the innermost frame that has a file other than this
# runtime, plus the lines into any braced body evaluated on the way (a RULECHECK body run by `uplevel` is an
# `eval` frame whose line counts from the body's first line, which is the line of its opening brace).
proc ::vyges_tvf::where {} {
    variable self
    set off 0
    for {set l [expr {[info frame] - 2}]} {$l >= 1} {incr l -1} {
        set f [info frame $l]
        if {[dict exists $f file]} {
            if {[file normalize [dict get $f file]] eq $self} continue
            return [list [file tail [dict get $f file]] [expr {[dict get $f line] + $off}]]
        }
        if {[dict get $f type] eq "eval" && [dict exists $f line]} {
            incr off [expr {[dict get $f line] - 1}]
        }
    }
    return [list ? 0]
}

proc ::vyges_tvf::clean {s} {
    return [string map [list "\t" " " "\r" ""] $s]
}

# Write rule text; a text of several lines keeps one source line per line.
proc ::vyges_tvf::emit {text {loc {}}} {
    variable out
    if {$loc eq ""} { set loc [where] }
    lassign $loc f l
    foreach ln [split $text "\n"] {
        puts $out "T\t$f\t$l\t[clean $ln]"
        incr l
    }
}

proc ::vyges_tvf::problem {msg {loc {}}} {
    variable out
    variable problems
    if {$loc eq ""} { set loc [where] }
    lassign $loc f l
    incr problems
    puts $out "P\t$f\t$l\t[clean [string map [list "\n" " "] $msg]]"
}

# A statement command's words, written as one statement. Words are joined by single blanks as the script
# gave them: a quoted word is one Tcl word but rule text, not a string (decks write `OUTLAYER "A AND B"`).
proc ::vyges_tvf::words {words} {
    return [join $words " "]
}

namespace eval ::tvf {
    # VERBATIM text: the text, written as is (braces keep the script from substituting in it).
    proc VERBATIM {args} {
        if {[llength $args] != 1} {
            ::vyges_tvf::problem "VERBATIM takes one text argument, got [llength $args]"
        }
        ::vyges_tvf::emit [join $args " "]
    }

    # RULECHECK name body: a rule check. Writes `name {`, runs body (a script) in the caller's scope, so the
    # statements it calls write the rule body, then `}`.
    proc RULECHECK {args} {
        set loc [::vyges_tvf::where]
        if {[llength $args] != 2} {
            ::vyges_tvf::problem "RULECHECK takes a name and a body, got [llength $args] arguments" $loc
            return
        }
        lassign $args name body
        ::vyges_tvf::emit "$name \{" $loc
        uplevel 1 $body
        lassign $loc f l
        ::vyges_tvf::emit "\}" [list $f [expr {$l + [regexp -all "\n" $body]}]]
    }

    # SETLAYER name = expression...: a derived layer, written `name = expression`.
    proc SETLAYER {args} {
        if {[lindex $args 1] ne "="} {
            ::vyges_tvf::problem "SETLAYER needs `name = expression`, got: [join $args { }]"
        }
        ::vyges_tvf::emit [::vyges_tvf::words $args]
    }

    # OUTLAYER expression...: a rule check's output, written as a body statement.
    proc OUTLAYER {args} {
        ::vyges_tvf::emit [::vyges_tvf::words $args]
    }

    # @ text...: a rule check's description line, its words written in Tcl list form (a braced word keeps
    # its braces, a lone bracket is quoted): the tool's own expansion of a public deck writes them so.
    proc @ {args} {
        ::vyges_tvf::emit "@ $args"
    }

    # // text...: a comment line of the rule text (written, and dropped by the reader as any comment).
    proc // {args} {
        ::vyges_tvf::emit "// [::vyges_tvf::words $args]"
    }

    # echo_svrf on|off: whether the tool echoes the rule text it compiles to its transcript; no rule text.
    proc echo_svrf {args} {}

    # Global variables: values a run keeps between the scripts it reads (set by an earlier script of the same
    # run, or by the tool's own setup). The reader runs one deck, so none exists until the deck sets one.
    variable globals [dict create]
    proc set_global_variable {name value} {
        variable globals
        dict set globals $name $value
        return $value
    }
    proc exists_global_variable {name} {
        variable globals
        return [dict exists $globals $name]
    }
    proc get_global_variable {name} {
        variable globals
        if {![dict exists $globals $name]} {
            error "global variable `$name` was never set in this run"
        }
        return [dict get $globals $name]
    }

    # Rule-text statements called as commands (the decks call these at the top level and inside RULECHECK
    # bodies): the keyword and its words, written as one statement.
    foreach kw {LAYER CONNECT GROUP LABEL LVS TEXT VIRTUAL COPY DFM PORT MASK LAYOUT} {
        proc $kw {args} [list ::vyges_tvf::emit_statement $kw]
    }

    # The decks call the commands in lower case too (`rulecheck`, `setlayer`): every command here answers to
    # its lower-case spelling.
    foreach c [info commands ::tvf::*] {
        set t [namespace tail $c]
        if {[string tolower $t] ne $t && [info commands ::tvf::[string tolower $t]] eq ""} {
            interp alias {} ::tvf::[string tolower $t] {} $c
        }
    }
    namespace export *
}

proc ::vyges_tvf::emit_statement {kw} {
    upvar 1 args a
    emit [words [linsert $a 0 $kw]] [where]
}

# A command the deck calls that is neither Tcl's nor one above: reported where it was called, and the run
# goes on with an empty result (a vendor-tool command whose output cannot be known here).
rename ::unknown ::vyges_tvf::tcl_unknown
proc ::unknown {args} {
    ::vyges_tvf::problem "command `[lindex $args 0]` is not available to the reader (not a Tcl command, not a script command it implements)"
    return ""
}

# A package Tcl cannot find: reported, then taken as provided (empty) so the deck goes on; a namespace the
# deck imports from it must exist for `namespace import` (names from the decks).
proc ::vyges_tvf::package_unknown {name args} {
    problem "package `$name` is a tool package, not available to the reader; its commands give no rule text"
    package provide $name 0
}
package unknown ::vyges_tvf::package_unknown
namespace eval ::device {}

proc ::vyges_tvf::run {deck outfile} {
    variable out
    set out [open $outfile w]
    fconfigure $out -encoding utf-8
    set code [catch {uplevel #0 [list source $deck]} msg opts]
    if {$code == 1} {
        # the innermost deck location of the error
        set loc [list [file tail $deck] 0]
        if {[dict exists $opts -errorinfo]} {
            set ei [dict get $opts -errorinfo]
            if {[regexp {\(file "([^"]+)" line (\d+)\)} $ei -> ef el]} {
                set loc [list [file tail $ef] $el]
            }
        }
        problem "the script stopped with an error: $msg" $loc
    }
    close $out
}

::vyges_tvf::run [lindex $argv 0] [lindex $argv 1]
