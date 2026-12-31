#!/usr/bin/env perl
# Per-key checks for localized strings files, used by sync-upstream.sh when an upstream commit conflicts with
# Shortcut's version of a strings file.
#
#   merge-strings.pl merge <xml|strings> <base> <ours> <theirs> <merged>
#     <merged> is the hunk-level merge that takes upstream's side in conflicting hunks. Prints the corrected
#     merge on stdout and one line per finding on stderr. For every key:
#       - Shortcut changed it (beyond the app name and links that rebrand.sh rewrites) and upstream did not:
#         the merged file must have Shortcut's entry; it is put back if the hunk merge replaced it;
#       - both changed it differently, or upstream deleted a key Shortcut changed, or Shortcut's key would be
#         missing or come back after Shortcut deleted it: a conflict for a human;
#       - otherwise upstream's text stands.
#     Entries inside comments are ignored; duplicate keys in the result are conflicts.
#     Exit 0 if the result is usable, 1 if not, anything else on an error.
#   merge-strings.pl changed <base> <ours>
#     Exit 0 if <ours> differs from <base> by more than branding, 1 if not.
use strict;
use warnings;

sub slurp { my ($f) = @_; open(my $fh, '<', $f) or die "$f: $!"; local $/; my $s = <$fh>; return defined $s ? $s : ''; }

# Undo what tools/shortcut/rebrand.sh does, so a Shortcut entry that only differs by branding counts as unchanged.
sub norm {
  my ($s) = @_;
  return undef unless defined $s;
  $s =~ s#https://github\.com/akashpopat/shortcut/issues#support\@comaps.app#g;
  $s =~ s#https://github\.com/akashpopat/shortcut#https://www.comaps.app/download/#g;
  $s =~ s#https?://(?:www\.)?comaps\.app/download/?#https://www.comaps.app/download/#g;
  $s =~ s#Shortcut#CoMaps#g;
  return $s;
}
sub same { my ($x, $y) = @_; return 1 if !defined $x && !defined $y; return 0 if !defined $x || !defined $y; return $x eq $y; }

# The text with comments replaced by spaces of the same length, so entries inside comments are not
# matched and offsets stay valid for the original text.
sub mask {
  my ($type, $text) = @_;
  my $blank = sub { my $c = shift; $c =~ s/[^\n]/ /g; return $c; };
  if ($type eq 'xml') { $text =~ s{(<!--.*?-->)}{$blank->($1)}seg; }
  else { $text =~ s{("(?:[^"\\]|\\.)*")|(/\*.*?\*/|//[^\n]*)}{defined $2 ? $blank->($2) : $1}seg; }
  return $text;
}

# key => [entry texts in file order], comments ignored
sub entries {
  my ($type, $text) = @_;
  $text = mask($type, $text);
  my %e;
  if ($type eq 'xml') {
    while ($text =~ m{(<(string-array|plurals|string)(?=[\s>/])[^>]*?\bname="([^"]+)"[^>]*?(?:/>|>.*?</\2\s*>))}sg) {
      push @{ $e{$3} }, $1;
    }
  } else {
    while ($text =~ m{^([ \t]*"((?:[^"\\]|\\.)*)"\s*=\s*"(?:[^"\\]|\\.)*"\s*;)}mg) { push @{ $e{$2} }, $1; }
  }
  return \%e;
}

my $mode = shift @ARGV // '';
if ($mode eq 'changed') {
  my ($base, $ours) = @ARGV;
  exit(norm(slurp($base)) eq norm(slurp($ours)) ? 1 : 0);
}
die "usage: $0 merge <xml|strings> base ours theirs merged | $0 changed base ours\n" unless $mode eq 'merge' && @ARGV == 5;
my ($type, @files) = @ARGV;
die "unknown type $type\n" unless $type eq 'xml' || $type eq 'strings';
my ($bt, $ot, $tt, $mt) = map { slurp($_) } @files;
my ($B, $O, $T) = map { entries($type, $_) } ($bt, $ot, $tt);
my $M = entries($type, $mt);
my $first = sub { my ($h, $k) = @_; return $h->{$k} ? $h->{$k}[0] : undef; };

my $bad = 0;
my %keys = map { $_ => 1 } (keys %$B, keys %$O, keys %$T);
for my $k (sort keys %keys) {
  my ($b, $o, $t) = map { $first->($_, $k) } ($B, $O, $T);
  my $m = $first->($M, $k);
  my $ours_changed = !same(norm($o), norm($b));
  next unless $ours_changed;
  my $theirs_changed = !same($t, $b);
  if ($theirs_changed) {
    next if same(norm($o), norm($t));    # both made the same change
    print STDERR "conflict: $k: changed by Shortcut and upstream\n";
    $bad = 1;
  } elsif (!defined $o) {
    if (defined $m) { print STDERR "conflict: $k: deleted by Shortcut but present in the merge\n"; $bad = 1; }
  } elsif (!defined $m) {
    print STDERR "conflict: $k: Shortcut's entry is missing from the merge\n";
    $bad = 1;
  } elsif ($m ne $o) {
    my $i = index(mask($type, $mt), $m);
    die "internal error: entry for $k not found\n" if $i < 0;
    substr($mt, $i, length $m) = $o;
    $M = entries($type, $mt);
    print STDERR "kept: $k\n";
  }
}
for my $k (sort keys %$M) {
  if (@{ $M->{$k} } > 1) { print STDERR "conflict: $k: duplicate key in the merge\n"; $bad = 1; }
}
print $mt;
exit $bad;
