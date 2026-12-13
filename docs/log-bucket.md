# The robot log bucket

Robot logs are mirrored to a Cloudflare R2 bucket, decided in [#114] and
provisioned in [#137]. The log watcher ([#171]) uploads with `rclone copy`.

[#114]: https://github.com/Drew-Robotics/2027beta/issues/114
[#137]: https://github.com/Drew-Robotics/2027beta/issues/137
[#171]: https://github.com/Drew-Robotics/2027beta/issues/171

| | |
| --- | --- |
| Cloudflare account | `drewrobotics` |
| Account id | `f139d763ba53a9b14bdcaabc96791ba5` |
| Bucket | `robotlogs` (location WNAM, default jurisdiction, Standard class) |
| S3 endpoint | `https://f139d763ba53a9b14bdcaabc96791ba5.r2.cloudflarestorage.com` |
| Layout | Flat, keyed by filename. No prefixes. |

## No token can delete or overwrite

R2 has no write-only token: the narrowest permission that can upload, Object
Read & Write, can also delete. Deletion is stopped by a **bucket lock rule**
instead: `keep-every-log`, no prefix, indefinite. It binds both tokens, and a
blocked request fails with HTTP 409 `ObjectLockedByBucketPolicy`.

Consequences:

- Re-uploading a file whose contents changed fails with 409. Upload closed
  logs only, and pass `--ignore-existing` so rclone never tries to update an
  object that is already there.
- A log uploaded before the robot renames it (`WPILIB_TBD_*` to its final
  name) stays in the bucket under the old name for good, beside the renamed
  copy.
- Nothing prunes the bucket. Retention is still undecided; when it is decided,
  an account admin replaces the rule with an age-based one
  (`cf r2 buckets locks replace robotlogs`) or removes objects after disabling
  it. Only someone signed in to the Cloudflare account can do that, not either
  token.

## The two tokens

Both are **account-owned** API tokens, so they survive any one person leaving,
and both are scoped to this bucket alone. They are listed in the dashboard
under Manage account → Account API tokens.

| Token | Permission | For | rclone remote |
| --- | --- | --- | --- |
| `robotlogs-write` | Object Read & Write | machines that run the log watcher | `robotlogs-write` |
| `robotlogs-read` | Object Read only | anyone reading logs back | `robotlogs-read` |

Verified on 2026-12-12: the write token uploads; the read token reads and
lists objects, and gets 403 on upload and delete; the write token gets 409 on
delete and on overwrite.

As of 2026-12-12 both stanzas exist on one machine only, the workstation that
created them. No watcher machine holds one yet.

## Where the secrets live

In rclone's own config file, outside the repo, never in git or an issue:

- Windows: `%APPDATA%\rclone\rclone.conf`
- Linux and macOS: `~/.config/rclone/rclone.conf`

One stanza per token, named for it. A machine gets only the token it needs:
the watcher machines hold `robotlogs-write` and nothing else. The read stanza
differs only in its name and keys.

```ini
[robotlogs-write]
type = s3
provider = Cloudflare
access_key_id = <token id>
secret_access_key = <SHA-256 of the token value>
endpoint = https://f139d763ba53a9b14bdcaabc96791ba5.r2.cloudflarestorage.com
no_check_bucket = true
```

`no_check_bucket` is required: a bucket-scoped token cannot see or create
buckets, only the objects in this one, and rclone otherwise tries to. Paths
are `robotlogs-write:robotlogs`.

The secret is shown once, at creation. To set up another machine, copy the
stanza from one that has it; if none does, roll the token (dashboard, or
`cf accounts tokens roll`) and update every machine that holds it.
